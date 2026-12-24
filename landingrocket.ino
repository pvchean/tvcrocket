// SPDX-License-Identifier: MIT
// ============================================================================
// landingrocket.ino — starter flight stack for a thrust-vectoring lander:
// ESKF state estimation (MPU-9250 + NEO-M8N) wired to an EXAMPLE hold/hover
// controller (example_control.h) that others can replace.
//
// Self-contained sketch: every header lives in this folder. The estimator and
// control headers have no Arduino dependency; test/ runs the estimator on a
// host computer (see README.md).
//
// Hardware (ESP32):
//   MPU-9250   I2C  SDA=GPIO21 SCL=GPIO22, addr 0x68 (AD0 low).
//              AK8963 magnetometer reached directly on the bus at 0x0C via
//              the MPU-9250 I2C pass-through (bypass) mode.
//   NEO-M8N    UART1 RX=GPIO16 TX=GPIO17, 9600 8N1 (factory default);
//              the sketch changes it to 115200 with UBX output only.
//
// Frames (eskf_math.h): NED world (x North, y East, z Down); body frame
// x fwd, y right, z DOWN. The IMU is mounted with chip X forward and chip Z
// up, thus chip Y points LEFT: toBody_() negates Y and Z (a 180 deg turn
// about X). To negate Z only would give a left-handed frame.
//
// Rates:
//   IMU predict + control  200 Hz (SMPLRT_DIV=4; DLPF accel 44.8 Hz / gyro 41 Hz)
//   GPS update               5 Hz (CFG-RATE 200 ms + CFG-MSG NAV-PVT)
//   Mag update               8 Hz (AK8963 continuous mode 1, DRDY-gated)
//
// Startup (vehicle stationary on the ground, any attitude):
//   1. Wait for the first valid GPS fix; it defines the local NED origin.
//   2. Collect ~1 s of accel and gyro samples; require stationary (mean |a| within
//      1.0 m/s^2 of g, per-axis std < 0.3 m/s^2) and a fix younger than 2 s.
//   3. Init the ESKF: position/velocity zero, roll/pitch/yaw from mean
//      accel + one mag sample; gyro bias from the mean gyro (yaw falls back to 0
//      if no mag sample is available yet).
//
// CONTROL — the example is deliberately thin (see example_control.h):
//   Once ARMED, the cascade controller holds the position captured at arm
//   time (bumpless start; yaw likewise). Serial commands at 115200 baud:
//     arm / disarm
//     pos <x> <y> <z>    position setpoint [m, NED, relative to the origin]
//     yaw <deg>          yaw setpoint [deg]
//   Effector commands (total thrust, 2 gimbal angles, 2 rotor speeds) are
//   passed to writeEffectors() — the stub where ESC/servo output goes — and
//   appear in the 5 Hz telemetry line.
//
// Local NED: equirectangular projection about the first fix (accurate to
// <0.01% over 1 km — ample for this vehicle).
// ============================================================================
#include <Arduino.h>
#include "mpu9250_driver.h"
#include "ubx_m8n.h"
#include "eskf_core.h"
#include "nav_state.h"
#include "example_control.h"

using namespace eskf;

// ------------------------------------------------------------ pins/rates ---
constexpr int kI2cSda = 21;
constexpr int kI2cScl = 22;
constexpr int kGpsRx  = 16;  // UART1 <- GPS TX
constexpr int kGpsTx  = 17;  // UART1 -> GPS RX
constexpr uint32_t kGpsBaud = 9600;  // NEO-M8 factory-default UART1 rate
constexpr uint32_t kGpsFastBaud = 115200;  // rate after setup

constexpr float kImuDt = 0.005f;               // 200 Hz IMU output rate
constexpr uint32_t kImuDtUs = (uint32_t)(kImuDt * 1e6f);
constexpr uint32_t kMagPeriodMs = 110;         // poll mag a touch faster than
                                               // the 8 Hz ODR (DRDY gates)
constexpr uint32_t kTelemPeriodMs = 200;       // 5 Hz telemetry

// SET THESE for your vehicle and location.
constexpr float kFieldDeclDeg = 0.0f;    // magnetic declination [deg, +east] (WMM)
// Hard-iron offset [uT, body frame], from the `magcal` serial command.
constexpr float kMagOffsetUt[3] = {0.0f, 0.0f, 0.0f};
// GPS antenna position from the IMU [m, body frame: forward, right, down].
constexpr float kGpsLever[3] = {0.0f, 0.0f, 0.0f};
// GPS measurement delay [s]. ArduPilot AP_GPS_UBLOX::get_lag() uses 0.12 s for
// the M8, from flight logs.
constexpr float kGpsDelay = 0.12f;

constexpr float kEarthRadius = 6371000.0f;  // m (equirectangular projection)

// --------------------------------------------------------------- globals ---
drv::MPU9250 g_imu;
ubx::Parser  g_gps;

// Datasheet-derived noise settings (sources: docs/eskf-simulation-report.md).
EskfConfig makeConfig() {
  EskfConfig c{};
  c.arw   = 0.01f * kDeg2Rad;     // MPU-9250 gyro ARW 0.01 deg/s/sqrt(Hz)
  c.vrw   = 900e-6f * kGravity;   // 3 x MPU-9250 accel noise 300 ug/sqrt(Hz)
  c.gyro_sf  = 0.03f;             // gyro scale tolerance +-3 %
  c.accel_sf = 0.01f;             // accel scale/cross-axis; covers vibration
  c.gate_sigma = 5.0f;            // GPS outlier gate
  c.max_reject = 10;              // 2 s at 5 Hz, then trust the GPS again
  c.gps_lever = v3(kGpsLever[0], kGpsLever[1], kGpsLever[2]);
  // Bias drift is mostly thermal (0.24 deg/s/C, 1.5 mg/C max. per datasheet).
  // These are tuning values: too small and the filter stops tracking the bias.
  c.bg_rw = 4e-4f;                // gyro bias random walk (rad/s^2)/sqrt(Hz)
  c.ba_rw = 5e-4f;                // accel bias random walk (m/s^2)/sqrt(Hz)
  c.r_gps_pos = 2.12f;            // NEO-M8 position 1-sigma per axis [m]
  c.r_gps_vel = 0.074f;           // NEO-M8 velocity 1-sigma per axis [m/s]
  c.r_yaw     = 5.0f * kDeg2Rad;  // mag heading, incl. calibration error
  c.p0_att = 0.1f;                // rad
  c.p0_vel = 0.5f;                // m/s
  c.p0_pos = 5.0f;                // m
  c.p0_bg  = 0.2f * kDeg2Rad;     // residual after the startup gyro average
  c.p0_ba  = 0.06f * kGravity;    // accel zero-g tol ±60 mg
  return c;
}
EskfConfig g_cfg = makeConfig();
Eskf g_eskf(g_cfg);

// Example controller — replace example_control.h to fly a different
// algorithm (contract documented there).
landing::ExampleControl g_ctrl;
landing::EffectorCmd g_cmd{};   // latest effector command (telemetry / output)

bool g_armed = false;
Vec3 g_p_sp{0, 0, 0};           // position setpoint [m, NED]
float g_yaw_sp = 0.0f;          // yaw setpoint [rad]

// ------------------------------------------------- startup state machine ---
enum InitState : uint8_t {
  kWaitFix,      // waiting for first valid GPS fix (defines NED origin)
  kCollectAccel, // collecting stationary accel statistics (~1 s windows)
  kRunning,      // ESKF initialized; normal operation
};
InitState g_initState = kWaitFix;

bool     g_originSet = false;
double   g_lat0 = 0.0, g_lon0 = 0.0;   // NED origin [deg]
float    g_h0 = 0.0f;                  // NED origin altitude [m MSL]
uint32_t g_lastPvtMs = 0;              // millis() of last valid 3D fix
uint32_t g_lastGpsUsedMs = 0;          // millis() of last fix the filter accepted
uint32_t g_collectStartMs = 0;         // start of current stationary window

// Stationary-detection stats (running mean + per-axis variance of accel).
Vec3 g_accSum{0, 0, 0}, g_accSumSq{0, 0, 0}, g_gyroSum{0, 0, 0};
uint32_t g_accN = 0;

Vec3 g_lastMag{0, 0, 0};               // last valid mag sample (body, Tesla)
uint32_t g_lastMagMs = 0;

// Chip frame (x fwd, y LEFT, z UP as mounted) -> body frame (y right, z down).
inline void toBody_(float v[3]) { v[1] = -v[1]; v[2] = -v[2]; }

// GPS lat/lon/MSL -> local NED (equirectangular projection about origin).
// Double precision for the lat/lon difference: raw 1e-7-deg values (~1e9)
// would lose meters of precision in float.
Vec3 pvtToNed_(const ubx::NavPvt& p) {
  const double lat0r = g_lat0 * kDeg2Rad;
  const double dLat = (double)p.lat * 1e-7 - g_lat0;
  const double dLon = (double)p.lon * 1e-7 - g_lon0;
  const float x = (float)(dLat * kDeg2Rad * kEarthRadius);
  const float y = (float)(dLon * kDeg2Rad * kEarthRadius * cos(lat0r));
  const float z = -((float)p.hMSL * 1e-3f - g_h0);  // hMSL up -> NED down
  return v3(x, y, z);
}

void collectStill_(const Vec3& a, const Vec3& w) {
  g_gyroSum = g_gyroSum + w;
  g_accSum = g_accSum + a;
  g_accSumSq.x += a.x * a.x;
  g_accSumSq.y += a.y * a.y;
  g_accSumSq.z += a.z * a.z;
  g_accN++;
}

// Stationary? Mean specific force within 1.0 m/s^2 of g (accel zero-g
// tolerance is up to 80 mg),
// per-axis std < 0.3 m/s^2. Caller must ensure enough samples.
bool stationary_(Vec3* meanOut) {
  const float invN = 1.0f / (float)g_accN;
  const Vec3 m = g_accSum * invN;
  const Vec3 var = {g_accSumSq.x * invN - m.x * m.x,
                    g_accSumSq.y * invN - m.y * m.y,
                    g_accSumSq.z * invN - m.z * m.z};
  if (fabsf(norm(m) - kGravity) > 1.0f) return false;
  if (var.x > 0.09f || var.y > 0.09f || var.z > 0.09f) return false;  // std>0.3
  *meanOut = m;
  return true;
}

// Called every loop while collecting: init the ESKF once the vehicle has been
// stationary for a full window with a fresh fix; otherwise restart the
// window every 5 s so a vehicle that was moved re-collects cleanly.
void tickStartup_() {
  if (g_initState != kCollectAccel) return;
  const uint32_t nowMs = millis();
  Vec3 meanAccel;
  // With a working magnetometer, wait for a fresh sample: a start at yaw 0 would
  // be wrong by up to 180 deg.
  const bool magFresh = nowMs - g_lastMagMs < 250;
  if (g_imu.magReady() && !magFresh) return;
  if (g_accN >= 200 && stationary_(&meanAccel) &&
      nowMs - g_lastPvtMs <= 2000) {
    // No magnetometer: zero field, yaw starts at 0 and is marked not valid.
    const Vec3 magBody = magFresh ? g_lastMag : v3(0, 0, 0);
    g_eskf.init(v3(0, 0, 0), v3(0, 0, 0), meanAccel, magBody,
                kFieldDeclDeg * kDeg2Rad, g_gyroSum * (1.0f / (float)g_accN));
    g_initState = kRunning;
    Serial.println(F("[eskf] initialized (stationary start)"));
    return;
  }
  if (nowMs - g_collectStartMs > 5000) {  // still moving: fresh window
    g_accSum = v3(0, 0, 0);
    g_accSumSq = v3(0, 0, 0);
    g_gyroSum = v3(0, 0, 0);
    g_accN = 0;
    g_collectStartMs = nowMs;
  }
}

// One decoded NAV-PVT frame: set origin on first fix, feed GPS updates.
void handlePvt_() {
  const ubx::NavPvt& p = g_gps.pvt();
  g_gps.clearPvt();
  if (!p.fixOk()) return;
  g_lastPvtMs = millis();  // age of the last USABLE fix
  if (!g_originSet) {
    g_lat0 = (double)p.lat * 1e-7;
    g_lon0 = (double)p.lon * 1e-7;
    g_h0 = (float)p.hMSL * 1e-3f;
    g_originSet = true;
    if (g_initState == kWaitFix) {
      g_initState = kCollectAccel;
      g_collectStartMs = millis();
    }
  }
  if (g_initState == kRunning) {
    if (g_eskf.updateGps(pvtToNed_(p),
                     v3(p.velN * 1e-3f, p.velE * 1e-3f, p.velD * 1e-3f),
                     p.hAcc * 1e-3f, p.vAcc * 1e-3f, p.sAcc * 1e-3f,
                     kGpsDelay))
      g_lastGpsUsedMs = millis();
  }
}

// ------------------------------------------------------- serial commands ---
// 115200-baud line interface: arm / disarm / pos x y z / yaw deg / magcal.
bool g_magCal = false;             // `magcal` running: collect field extremes
Vec3 g_magMin{0, 0, 0}, g_magMax{0, 0, 0};
char g_line[64];
uint8_t g_lineLen = 0;

void pollSerial_() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (g_lineLen > 0) {
        g_line[g_lineLen] = 0;
        handleLine_(g_line);
        g_lineLen = 0;
      }
    } else if (g_lineLen < sizeof(g_line) - 1) {
      g_line[g_lineLen++] = c;
    }
  }
}

void handleLine_(char* s) {
  int n = (int)strlen(s);
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = 0;
  float a = 0.0f, b = 0.0f, c = 0.0f;
  if (sscanf(s, "pos %f %f %f", &a, &b, &c) == 3) {
    g_p_sp = v3(a, b, c);
    Serial.printf("[cmd] pos setpoint %.2f %.2f %.2f m%s\n", a, b, c,
                  g_armed ? "" : " (applies on arm)");
    return;
  }
  if (sscanf(s, "yaw %f", &a) == 1) {
    g_yaw_sp = a * kDeg2Rad;
    Serial.printf("[cmd] yaw setpoint %.1f deg%s\n", a,
                  g_armed ? "" : " (applies on arm)");
    return;
  }
  if (strcmp(s, "magcal") == 0 && !g_armed) {
    g_magCal = !g_magCal;
    if (g_magCal) {
      g_magMin = v3(1, 1, 1);
      g_magMax = v3(-1, -1, -1);
      Serial.println(F("[mag] turn the vehicle through all directions, then "
                       "send magcal again"));
    } else {
      const Vec3 o = (g_magMin + g_magMax) * 0.5e6f;
      Serial.printf("[mag] kMagOffsetUt = {%.1ff, %.1ff, %.1ff}\n", o.x, o.y, o.z);
    }
    return;
  }
  if (strcmp(s, "arm") == 0) {
    arm_();
    return;
  }
  if (strcmp(s, "disarm") == 0) {
    disarm_();
    return;
  }
  Serial.printf("[cmd] unknown: '%s' (arm | disarm | pos x y z | yaw deg | magcal)\n",
                s);
}

// Arm: cold-start the controller and capture the CURRENT state as the hold
// setpoint (bumpless start — no step into the PIDs).
void arm_() {
  if (g_initState != kRunning) {
    Serial.println(F("[cmd] cannot arm: estimator not initialized yet"));
    return;
  }
  g_armed = true;
  g_ctrl.begin();
  g_p_sp = g_eskf.position();
  g_yaw_sp = eulerFromQuat(g_eskf.attitude()).z;
  Serial.printf("[cmd] ARMED: hold pos %.2f %.2f %.2f m, yaw %.1f deg\n",
                g_p_sp.x, g_p_sp.y, g_p_sp.z, g_yaw_sp * kRad2Deg);
}

void disarm_() {
  g_armed = false;
  g_cmd = landing::EffectorCmd{};  // idle commands
  Serial.println(F("[cmd] DISARMED"));
}

// ---------------------------------------------------------------- effects ---
// TODO(replace): drive the real actuators from cmd — e.g. LEDC PWM for the
// gimbal servos (angles) and ESCs (rotor speeds), plus whatever arming /
// failsafe logic the airframe needs. The starter package only prints them.
void writeEffectors(const landing::EffectorCmd& cmd) {
  (void)cmd;
}

// ------------------------------------------------------------- setup/loop --
void setup() {
  Serial.setTxBufferSize(1024);  // telemetry must not block the 200 Hz loop
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(F("[eskf] landingrocket startup"));

  // --- GPS UART + bootstrap: 5 Hz nav rate, request NAV-PVT ----------------
  // 9600 baud cannot carry the default NMEA output at 5 Hz, so UART1 is set to
  // 115200 baud with UBX only. The port message goes out at both rates because
  // the receiver keeps its rate when only the ESP32 resets. Repeated in case the
  // receiver is busy; re-sending is idempotent.
  Serial1.setRxBufferSize(1024);
  Serial1.begin(kGpsBaud, SERIAL_8N1, kGpsRx, kGpsTx);
  for (int i = 0; i < 3; ++i) {
    Serial1.updateBaudRate(kGpsBaud);
    ubx::Parser::sendCfgPrtUart1(Serial1, kGpsFastBaud);
    Serial1.flush();
    delay(50);
    Serial1.updateBaudRate(kGpsFastBaud);
    delay(50);
    ubx::Parser::sendCfgPrtUart1(Serial1, kGpsFastBaud);
    ubx::Parser::sendCfgRate(Serial1, 200);   // 200 ms -> 5 Hz nav solutions
    ubx::Parser::sendCfgMsg(Serial1, ubx::kClassNav, ubx::kIdNavPvt, 1);
    delay(150);
  }

  // --- IMU ------------------------------------------------------------------
  if (!g_imu.begin(kI2cSda, kI2cScl)) {
    Serial.println(F("[eskf] FATAL: MPU-9250 not found (check wiring)"));
    return;  // loop() keeps reporting the error
  }
  if (g_imu.beginMag()) {
    Serial.println(F("[eskf] MPU-9250 + AK8963 ready"));
  } else {
    Serial.println(F("[eskf] WARNING: AK8963 not found; running GPS+IMU "
                     "only (yaw drifts with gyro bias)"));
  }
  Serial.println(F("[eskf] commands: arm | disarm | pos x y z | yaw deg | "
                   "magcal"));
}

uint32_t g_nextImuUs = 0;
uint32_t g_lastImuUs = 0;         // micros() of the last good IMU sample
float g_dt = kImuDt;              // measured IMU interval [s]
float g_dtMax = 0.0f;             // longest interval since last telemetry [s]
uint32_t g_nextMagMs = 0;
uint32_t g_nextTelemMs = 0;

void loop() {
  if (!g_imu.ready()) {
    static uint32_t lastErrMs = 0;
    if (millis() - lastErrMs > 1000) {
      lastErrMs = millis();
      Serial.println(F("[eskf] FATAL: MPU-9250 not initialized"));
    }
    return;
  }

  pollSerial_();

  // --- drain GPS bytes into the UBX parser (handle each PVT immediately) ---
  while (Serial1.available() > 0) {
    if (g_gps.feed((uint8_t)Serial1.read())) handlePvt_();
  }

  // --- 200 Hz IMU read + ESKF predict ---------------------------------------
  const uint32_t now = micros();
  if ((int32_t)(now - g_nextImuUs) < 0) return;
  g_nextImuUs += kImuDtUs;
  if ((int32_t)(now - g_nextImuUs) >= 0) g_nextImuUs = now + kImuDtUs;  // late
  float accel[3], gyro[3];
  if (g_imu.readImu(accel, gyro)) {
    toBody_(accel);
    toBody_(gyro);
    // Integrate over the MEASURED interval: a late loop or a failed read must
    // not lose time.
    g_dt = g_lastImuUs ? (uint32_t)(now - g_lastImuUs) * 1e-6f : kImuDt;
    g_lastImuUs = now;
    g_dtMax = fmaxf(g_dtMax, g_dt);
    if (g_initState == kCollectAccel)
      collectStill_(v3(accel[0], accel[1], accel[2]),
                    v3(gyro[0], gyro[1], gyro[2]));
    g_eskf.predict(v3(gyro[0], gyro[1], gyro[2]),
                   v3(accel[0], accel[1], accel[2]), g_dt);
  }

  // --- ~8 Hz magnetometer update (DRDY-gated inside readMag) ----------------
  const uint32_t nowMs = millis();
  if (g_imu.magReady() && (int32_t)(nowMs - g_nextMagMs) >= 0) {
    g_nextMagMs = nowMs + kMagPeriodMs;
    float mag[3];
    if (g_imu.readMag(mag)) {
      toBody_(mag);
      if (g_magCal) {
        g_magMin = v3(fminf(g_magMin.x, mag[0]), fminf(g_magMin.y, mag[1]),
                      fminf(g_magMin.z, mag[2]));
        g_magMax = v3(fmaxf(g_magMax.x, mag[0]), fmaxf(g_magMax.y, mag[1]),
                      fmaxf(g_magMax.z, mag[2]));
      }
      g_lastMag = v3(mag[0], mag[1], mag[2]) -
                  v3(kMagOffsetUt[0], kMagOffsetUt[1], kMagOffsetUt[2]) * 1e-6f;
      g_lastMagMs = nowMs;
      if (g_initState == kRunning)
        g_eskf.updateMag(g_lastMag, kFieldDeclDeg * kDeg2Rad);
    }
  }

  // --- startup stationary gate / control / telemetry -------------------------
  tickStartup_();
  stepControl_();
  if ((int32_t)(nowMs - g_nextTelemMs) >= 0) {
    g_nextTelemMs = nowMs + kTelemPeriodMs;
    printTelemetry_();
  }
}

// ------------------------------------------------------ estimator output ---
// The state for a control system, at the time of the last IMU sample. Call it
// from the same task as loop(). See nav_state.h.
NavState readNavState() {
  NavState n;
  if (g_initState != kRunning) return n;  // all flags false
  const auto& P = g_eskf.cov();
  n.t_us = g_lastImuUs;
  n.q = g_eskf.attitude();
  n.euler = eulerFromQuat(n.q);
  n.p_ned = g_eskf.position();
  n.v_ned = g_eskf.velocity();
  n.w_body = g_eskf.rates();
  n.a_ned = g_eskf.accelNed();
  n.sig_tilt = g_eskf.sigmaTilt();
  n.sig_yaw = g_eskf.sigmaYaw();
  n.sig_pos_h = sqrtf(fmaxf(P[kIdxP][kIdxP], P[kIdxP + 1][kIdxP + 1]));
  n.sig_pos_v = sqrtf(P[kIdxP + 2][kIdxP + 2]);
  n.sig_vel = sqrtf(fmaxf(fmaxf(P[kIdxV][kIdxV], P[kIdxV + 1][kIdxV + 1]),
                          P[kIdxV + 2][kIdxV + 2]));
  if (g_eskf.hasGps()) n.gps_age = (millis() - g_lastGpsUsedMs) * 1e-3f;
  // IMU data must be fresh for any output to be valid. Limits: change them to
  // what your controller tolerates.
  const bool imuOk = (uint32_t)(micros() - g_lastImuUs) < 50000u;
  n.tilt_ok = imuOk && n.sig_tilt < 5.0f * kDeg2Rad;
  n.yaw_ok = imuOk && n.sig_yaw < 15.0f * kDeg2Rad;
  n.vel_ok = n.tilt_ok && n.gps_age < 2.0f && n.sig_vel < 1.0f;
  n.pos_ok = n.vel_ok && n.sig_pos_h < 5.0f;
  return n;
}

// One control cycle on the freshest estimate (200 Hz, same cadence as the
// IMU predict). No-op while disarmed.
void stepControl_() {
  if (!g_armed) return;
  landing::EstState est;
  const NavState nav = readNavState();
  est.q = nav.q;
  est.p_ned = nav.p_ned;
  est.v_ned = nav.v_ned;
  est.w_body = nav.w_body;
  g_cmd = g_ctrl.update(est, g_p_sp, g_yaw_sp, g_dt);
  writeEffectors(g_cmd);
}

void printTelemetry_() {
  const ubx::NavPvt& f = g_gps.pvt();  // last decoded frame (kept after clear)
  if (g_initState != kRunning) {
    Serial.printf("[init %u] fix=%u sv=%u hAcc=%umm age=%ums accN=%u\n",
                  (unsigned)g_initState, (unsigned)f.fixType, (unsigned)f.numSV,
                  (unsigned)f.hAcc, (unsigned)(millis() - g_lastPvtMs),
                  (unsigned)g_accN);
    return;
  }
  const NavState nav = readNavState();
  const Vec3 e = nav.euler, p = nav.p_ned, v = nav.v_ned;
  Serial.printf("att %.1f %.1f %.1f | pos %.1f %.1f %.1f | vel %.2f %.2f %.2f | "
                "T %.1f dP %.1f dR %.1f w1 %.1f w2 %.1f | m %.2f %s | "
                "ok %c%c%c%c rej %u | fix %u sv %u hAcc %umm age %ums | dtmax %.1fms\n",
                e.x * kRad2Deg, e.y * kRad2Deg, e.z * kRad2Deg,
                p.x, p.y, p.z, v.x, v.y, v.z,
                g_cmd.thrust, g_cmd.gimbal_pitch * kRad2Deg,
                g_cmd.gimbal_roll * kRad2Deg, g_cmd.rotor_w1, g_cmd.rotor_w2,
                g_ctrl.mHat(), g_armed ? "ARM" : "--",
                nav.tilt_ok ? 'T' : '-', nav.yaw_ok ? 'Y' : '-',
                nav.vel_ok ? 'V' : '-', nav.pos_ok ? 'P' : '-',
                (unsigned)g_eskf.gpsRejected(),
                (unsigned)f.fixType, (unsigned)f.numSV, (unsigned)f.hAcc,
                (unsigned)(millis() - g_lastPvtMs), g_dtMax * 1e3f);
  g_dtMax = 0.0f;
}
