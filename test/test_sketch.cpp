// End-to-end host test: runs the REAL landingrocket.ino (setup + loop) against
// simulated MPU-9250 / AK8963 registers and NEO-M8N UBX bytes, and compares the
// estimate with the simulated truth. Chip axes per PS-MPU-9250A-01 fig. 4 and 5.
#include <random>
#include "stub/Arduino.h"
#include "stub/Wire.h"
void handleLine_(char*); void arm_(); void disarm_(); void stepControl_(); void printTelemetry_();
#ifndef SKETCH
#define SKETCH "../landingrocket.ino"
#endif
#include SKETCH
uint64_t simUs = 0; Stream Serial; GpsPort Serial1; TwoWire Wire;
static std::mt19937 rng(7); static std::normal_distribution<float> N01(0, 1);
static float n(float s) { return s * N01(rng); }
static const float T0 = 15.0f;         // stationary until T0
struct Truth { Quat q; Vec3 p, v, a; };
static Truth truth(double t) {
  Truth x; const float s = t > T0 ? (float)(t - T0) : 0.0f, on = t > T0 ? 1.0f : 0.0f;
  x.q = quatFromEuler(.15f * sinf(.9f * s) + .05f, .12f * sinf(.7f * s) - .04f, 1.0f + .6f * sinf(.2f * s));
  const float A[3] = {3, 2, -1.5f}, w[3] = {.5f, .8f, .6f}; float p[3], v[3], a[3];
  for (int i = 0; i < 3; ++i) { p[i] = A[i] * (1 - cosf(w[i] * s)); v[i] = A[i] * w[i] * sinf(w[i] * s); a[i] = on * A[i] * w[i] * w[i] * cosf(w[i] * s); }
  x.p = v3(p[0], p[1], p[2]); x.v = v3(v[0], v[1], v[2]); x.a = v3(a[0], a[1], a[2]); return x;
}
static uint8_t accelCfg2 = 0, intPin = 0, akMode = 0; static uint64_t magSeen = 0;
static const Vec3 kBg = {.03f, -.04f, .02f}, kBa = {.25f, -.2f, .3f};   // chip-frame biases
void TwoWire::onWrite(uint8_t v) {
  if (addr == 0x68 && reg == 0x1D) accelCfg2 = v;
  if (addr == 0x68 && reg == 0x37) intPin = v;
  if (addr == 0x0C && reg == 0x0A) akMode = v;
}
static int16_t cnt(float x) { return (int16_t)lrintf(clampf(x, -32768, 32767)); }
void TwoWire::fill(uint8_t len) {
  const double t = simUs * 1e-6; uint8_t b[16] = {0};
  if (addr == 0x68 && reg == 0x75) b[0] = 0x71;
  if (addr == 0x68 && reg == 0x3B) {
    const Truth x = truth(t), y = truth(t - .005);   // mean rate over the last sample
    Quat d = qMul(qConj(y.q), x.q); if (d.w < 0) d = {-d.w, -d.x, -d.y, -d.z};
    const Vec3 w = v3(d.x, d.y, d.z) * (2 / .005f);
    const Vec3 f = qRotate(qConj(x.q), x.a - v3(0, 0, kGravity));
    // body (fwd,right,down) -> chip (fwd,left,up)
    const float a[3] = {f.x + kBa.x, -f.y + kBa.y, -f.z + kBa.z}, g[3] = {w.x + kBg.x, -w.y + kBg.y, -w.z + kBg.z};
    for (int i = 0; i < 3; ++i) {
      const int16_t ia = cnt((a[i] + n(.03f)) * 32768 / (16 * 9.80665f)), ig = cnt((g[i] + n(.0017f)) * 57.29578f * 32768 / 2000);
      b[2 * i] = (uint16_t)ia >> 8; b[2 * i + 1] = ia & 255; b[8 + 2 * i] = (uint16_t)ig >> 8; b[9 + 2 * i] = ig & 255;
    }
  }
  if (addr == 0x0C && reg == 0x00) b[0] = 0x48;
  if (addr == 0x0C && reg == 0x10) b[0] = b[1] = b[2] = 128;
  if (addr == 0x0C && reg == 0x02 && (akMode & 15) == 2) {
    const uint64_t k = simUs / 125000; b[0] = k != magSeen; magSeen = k;
    const float I = 66 * kDeg2Rad; const Vec3 m = qRotate(qConj(truth(t).q), v3(48 * cosf(I), 0, 48 * sinf(I)));
    const float chip[3] = {m.x, -m.y, -m.z}, ak[3] = {chip[1], chip[0], -chip[2]};
    for (int i = 0; i < 3; ++i) { const int16_t c = cnt((ak[i] + n(.6f)) / .6f); b[1 + 2 * i] = c & 255; b[2 + 2 * i] = (uint16_t)c >> 8; }
  }
  for (int i = 0; i < len; ++i) rx.push_back(b[i]);
}
size_t GpsPort::write(const uint8_t* b, size_t len) {   // receiver: accept valid frames at its own rate
  if (baud != rcvrBaud || len < 8 || b[0] != 0xB5 || b[1] != 0x62) return len;
  uint8_t x = 0, y = 0; for (size_t i = 2; i < len - 2; ++i) { x += b[i]; y += x; }
  if (x != b[len - 2] || y != b[len - 1]) return len;
  if (b[2] == 6 && b[3] == 0 && b[6] == 1) rcvrBaud = b[14] | b[15] << 8 | b[16] << 16 | (uint32_t)b[17] << 24;
  if (b[2] == 6 && b[3] == 1 && b[6] == 1 && b[7] == 7) pvtOn = b[8];
  return len;
}
static void put32(uint8_t* p, double v) { const int32_t i = (int32_t)llrint(v); memcpy(p, &i, 4); }
static unsigned nFix = 0;
static void sendPvt() {
  if (!Serial1.pvtOn || Serial1.baud != Serial1.rcvrBaud) return;
  const double tn = simUs * 1e-6;
  if (tn > 70 && tn < 76) return;                    // GPS outage
  Truth x = truth(tn - .12); uint8_t f[100] = {0xB5, 0x62, 1, 7, 92, 0}; uint8_t* p = f + 6;
  const double lat0 = 47.0, lon0 = 8.0, m2d = 57.29577951308232 / 6371000.0;
  if ((++nFix % 37) == 0) { x.p.x += 30; x.v.y -= 8; }  // bad fix
  p[20] = 3; p[21] = 1; p[23] = 12;
  put32(p + 24, 1e7 * (lon0 + (x.p.y + n(.8f)) * m2d / cos(lat0 / 57.29577951308232)));
  put32(p + 28, 1e7 * (lat0 + (x.p.x + n(.8f)) * m2d)); put32(p + 36, 1e3 * (400 - x.p.z + n(1.2f)));
  put32(p + 40, 1500); put32(p + 44, 2200); put32(p + 68, 100);
  put32(p + 48, 1e3 * (x.v.x + n(.07f))); put32(p + 52, 1e3 * (x.v.y + n(.07f))); put32(p + 56, 1e3 * (x.v.z + n(.07f)));
  uint8_t a = 0, b = 0; for (int i = 2; i < 98; ++i) { a += f[i]; b += a; } f[98] = a; f[99] = b;
  Serial1.rx.insert(Serial1.rx.end(), f, f + 100);
}
int main() {
  setup();
  bool lostSeen = false, tiltKept = true, okBefore = false, okAfter = false;
  uint64_t nextGps = simUs; double st = 0, sy = 0, sv = 0, mt = 0; long k = 0, ns = 0;
  while (simUs < 90000000ull) {
    simUs += 500;
    if (++k % 9973 == 0) simUs += 30000;             // occasional 30 ms loop stall
    if (simUs >= nextGps) { sendPvt(); nextGps += 200000; }
    loop();
    const double t = simUs * 1e-6;
    if (k % 40 == 0) {
      const NavState s = readNavState();
      const bool all = s.tilt_ok && s.yaw_ok && s.vel_ok && s.pos_ok;
      if (t > 69 && t < 69.9) okBefore = all;
      if (t > 73 && t < 75.9) { if (!s.vel_ok && !s.pos_ok) lostSeen = true; if (!s.tilt_ok) tiltKept = false; }
      if (t > 85) okAfter = all;
    }
    if (g_initState == kRunning && simUs > 35000000ull && k % 40 == 0) {
      const Truth x = truth(simUs * 1e-6);
      Quat z = qMul(x.q, qConj(g_eskf.attitude())); if (z.w < 0) z = {-z.w, -z.x, -z.y, -z.z};
      const Vec3 dv = x.v - g_eskf.velocity(); const double tilt = 4.0 * (z.x * z.x + z.y * z.y);
      st += tilt; mt = fmax(mt, tilt); sy += 4.0 * z.z * z.z; sv += dot(dv, dv); ns++;
    }
  }
  printf("initialized: %s, ACCEL_CONFIG_2 = %u\n", g_initState == kRunning ? "yes" : "NO (state never left startup)", accelCfg2);
  if (!ns) { puts("FAIL"); return 1; }
  const double T = sqrt(st / ns) * 57.3, Y = sqrt(sy / ns) * 57.3, V = sqrt(sv / ns);
  const bool ok = T < 0.7 && Y < 3 && V < 0.15 && accelCfg2 == 3;
  printf("tilt rms %.2f max %.2f deg | yaw rms %.2f deg | vel rms %.3f m/s  %s\n", T, sqrt(mt) * 57.3, Y, V, ok ? "PASS" : "FAIL");
  const bool fl = okBefore && lostSeen && tiltKept && okAfter;
  printf("valid flags: before outage %d, vel/pos cleared in outage %d, tilt kept %d, after %d; bad fixes rejected %u, covariance resets %u  %s\n",
         okBefore, lostSeen, tiltKept, okAfter, (unsigned)g_eskf.gpsRejected(), (unsigned)g_eskf.healthResets(), fl ? "PASS" : "FAIL");
  return !(ok && fl);
}
