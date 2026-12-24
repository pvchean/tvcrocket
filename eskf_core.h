// SPDX-License-Identifier: MIT
// ============================================================================
// eskf_core.h — Error-State Kalman Filter (ESKF) for tvdrone.
//
// 15-state indirect (error-state) filter:
//   dx = [ dtheta(3) | dv(3) | dp(3) | db_gyro(3) | db_accel(3) ]
// Nominal state: quaternion attitude q (body->NED), NED velocity/position,
// body-frame gyro/accel biases. Conventions in eskf_math.h.
//
// Prediction: IMU (gyro, specific force) at IMU rate.
// Updates: sequential scalar EKF steps for GPS pos/vel and mag heading.
// Compiled unchanged by the Arduino sketch and the host simulation.
//
// Numerics: float32 everywhere (the ESP32 has no double-precision FPU). The
// covariance stays positive because every step makes it symmetric again, the
// update uses the Joseph form, and the process noise is realistic. A covariance
// fault resets P and is counted (healthResets()). test/ compares this with a
// double-precision build (-DESKF_COV_T=double).
// ============================================================================
#pragma once

#include "eskf_math.h"
#include <stdint.h>
#include <string.h>

namespace eskf {

#ifndef ESKF_COV_T
#define ESKF_COV_T float
#endif
typedef ESKF_COV_T Cov;       // covariance scalar type

constexpr int kNx = 15;      // error-state dimension
constexpr int kIdxTh = 0;    // attitude error (rotation vector, body)
constexpr int kIdxV = 3;     // velocity error (NED)
constexpr int kIdxP = 6;     // position error (NED)
constexpr int kIdxBg = 9;    // gyro bias error (body)
constexpr int kIdxBa = 12;   // accel bias error (body)

// ---------------------------------------------------------------- config ---
struct EskfConfig {
  // Process-noise densities (datasheet-derived; see docs/eskf-simulation-report.md).
  float arw;      // gyro angle random walk, (rad/s)/sqrt(Hz)
  float vrw;      // accel velocity random walk, (m/s)/sqrt(Hz)
  float bg_rw;    // gyro bias random walk, (rad/s^2)/sqrt(Hz)
  float ba_rw;    // accel bias random walk, (m/s^2)/sqrt(Hz) ... per sqrt(Hz)
  // Measurement 1-sigma std deviations.
  float r_gps_pos;  // m per axis
  float r_gps_vel;  // m/s per axis
  float r_yaw;      // rad, magnetic heading (noise + calibration error)
  // Scale-factor and cross-axis errors, as a fraction. They add process noise in
  // proportion to the rate / specific force, so fast motion is not over-trusted.
  float gyro_sf;
  float accel_sf;
  // GPS handling.
  float gate_sigma;   // reject a fix with an innovation above this (0 = off)
  int max_reject;     // after this many rejections in a row, accept again
  Vec3 gps_lever;     // GPS antenna position from the IMU, body frame [m]
  // Initial covariance 1-sigma values.
  float p0_att;     // rad
  float p0_vel;     // m/s
  float p0_pos;     // m
  float p0_bg;      // rad/s
  float p0_ba;      // m/s^2
};

// --------------------------------------------------------------- filter ---
class Eskf {
 public:
  explicit Eskf(const EskfConfig& cfg) : cfg_(cfg) {}

  // Initialize nominal state from first GPS fix + level attitude estimate.
  // accel: body-frame specific force at rest; mag_body: measured body field
  // (zero vector -> yaw 0); decl: declination [rad]; gyro_bias: mean gyro at rest.
  void init(const Vec3& p0, const Vec3& v0, const Vec3& accel, const Vec3& mag_body,
            float decl = 0.0f, const Vec3& gyro_bias = Vec3{0, 0, 0}) {
    q_ = qFromAccelMag(accel, mag_body, decl);
    p_ = p0;
    v_ = v0;
    bg_ = gyro_bias;
    ba_ = v3(0, 0, 0);
    memset(dx_, 0, sizeof(dx_));
    have_yaw_ = dot(mag_body, mag_body) > 0.0f;
    w_ = v3(0, 0, 0);
    a_ned_ = v3(0, 0, 0);
    hist_n_ = 0;
    reject_run_ = 0;
    resetCov();
    initialized_ = true;
    gps_seen_ = false;
  }

  // Block-diagonal P0. Without a magnetometer the yaw is unknown.
  void resetCov() {
    Cov P[kNx][kNx];
    memset(P, 0, sizeof(P));
    const float a2 = cfg_.p0_att * cfg_.p0_att, y2 = have_yaw_ ? a2 : 1.0f;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        P[i][j] = (i == j ? a2 : 0.0f) + (y2 - a2) * Rmat(q_, 2, i) * Rmat(q_, 2, j);
    for (int i = 0; i < 3; ++i) {
      P[kIdxV + i][kIdxV + i] = cfg_.p0_vel * cfg_.p0_vel;
      P[kIdxP + i][kIdxP + i] = cfg_.p0_pos * cfg_.p0_pos;
      P[kIdxBg + i][kIdxBg + i] = cfg_.p0_bg * cfg_.p0_bg;
      P[kIdxBa + i][kIdxBa + i] = cfg_.p0_ba * cfg_.p0_ba;
    }
    memcpy(P_, P, sizeof(P_));
  }

  bool initialized() const { return initialized_; }
  bool hasGps() const { return gps_seen_; }

  // ------------------------------------------------------------- access --
  Quat attitude() const { return q_; }
  Vec3 velocity() const { return v_; }
  Vec3 position() const { return p_; }
  Vec3 gyroBias() const { return bg_; }
  Vec3 accelBias() const { return ba_; }
  Vec3 rates() const { return w_; }        // body rates, bias removed [rad/s]
  Vec3 accelNed() const { return a_ned_; } // gravity removed [m/s^2]
  const Cov (&cov() const)[kNx][kNx] { return P_; }
  uint32_t gpsRejected() const { return n_gps_rejected_; }
  uint32_t healthResets() const { return n_health_; }
  // 1-sigma tilt (worst horizontal axis bound) and yaw about NED Down [rad].
  float sigmaYaw() const { return sqrtf(fmaxf(yawVar(), 0.0f)); }
  float sigmaTilt() const {
    return sqrtf(fmaxf((float)(P_[0][0] + P_[1][1] + P_[2][2]) - yawVar(), 0.0f));
  }

  // ---------------------------------------------------------- prediction --
  // One IMU sample: gyro (rad/s, body), accel (m/s^2 specific force, body).
  void predict(const Vec3& gyro_raw, const Vec3& accel_raw, float dt) {
    if (!initialized_ || !(dt > 0.0f) || !finite(gyro_raw) || !finite(accel_raw)) return;
    const Vec3 wg = gyro_raw - bg_;            // bias-corrected rates
    const Vec3 wa = accel_raw - ba_;           // bias-corrected specific force

    // --- nominal state propagation ---
    q_ = qNormalize(qIntegrate(q_, wg, dt));
    const Vec3 g_ned = v3(0.0f, 0.0f, kGravity);
    w_ = wg;
    a_ned_ = qRotate(q_, wa) + g_ned;          // NED: +g along z
    v_ = v_ + a_ned_ * dt;
    p_ = p_ + v_ * dt;
    pushHist(dt);

    // --- error-state transition matrix Phi = I + F*dt (first order) ---
    // F blocks:
    //   dth: -[wg]x dth - dbg
    //   dv : -R [wa]x dth - R dba
    //   dp :  dv
    Cov F[kNx][kNx];
    memset(F, 0, sizeof(F));
    // attitude error block: -[wg]x
    F[kIdxTh + 0][kIdxTh + 1] = wg.z;  F[kIdxTh + 0][kIdxTh + 2] = -wg.y;
    F[kIdxTh + 1][kIdxTh + 0] = -wg.z; F[kIdxTh + 1][kIdxTh + 2] = wg.x;
    F[kIdxTh + 2][kIdxTh + 0] = wg.y;  F[kIdxTh + 2][kIdxTh + 1] = -wg.x;
    // gyro bias -> attitude error: -I
    F[kIdxTh + 0][kIdxBg + 0] = -1.0f;
    F[kIdxTh + 1][kIdxBg + 1] = -1.0f;
    F[kIdxTh + 2][kIdxBg + 2] = -1.0f;
    // accel bias -> velocity error: -R
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) F[kIdxV + r][kIdxBa + c] = -Rmat(q_, r, c);
    // attitude error -> velocity error: -R [wa]x
    {
      const float w[3] = {wa.x, wa.y, wa.z};
      // [wa]x = [[0,-wz,wy],[wz,0,-wx],[-wy,wx,0]]
      float C[3][3] = {{0.0f, -w[2], w[1]}, {w[2], 0.0f, -w[0]}, {-w[1], w[0], 0.0f}};
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) {
          float s = 0.0f;
          for (int k = 0; k < 3; ++k) s += Rmat(q_, a, k) * C[k][b];
          F[kIdxV + a][kIdxTh + b] = -s;
        }
    }
    // velocity error -> position error: +I
    for (int i = 0; i < 3; ++i) F[kIdxP + i][kIdxV + i] = 1.0f;

    // Phi = I + F*dt
    Cov Phi[kNx][kNx];
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j)
        Phi[i][j] = (i == j ? 1.0f : 0.0f) + F[i][j] * dt;

    // P <- Phi P Phi^T + Q ; Q = blkdiag(arw^2, vrw^2, 0, bg_rw^2, ba_rw^2)*dt
    // plus the scale-factor terms
    Cov Q[kNx][kNx];
    memset(Q, 0, sizeof(Q));
    const float sq_arw = cfg_.arw * cfg_.arw * dt;
    const float sq_vrw = cfg_.vrw * cfg_.vrw * dt;
    const float sq_asf = cfg_.accel_sf * cfg_.accel_sf * dot(wa, wa) * dt;
    const float sq_bg = cfg_.bg_rw * cfg_.bg_rw * dt;
    const float sq_ba = cfg_.ba_rw * cfg_.ba_rw * dt;
    for (int i = 0; i < 3; ++i) {
      const float kw = cfg_.gyro_sf * pick(wg, i);
      Q[kIdxTh + i][kIdxTh + i] = sq_arw + kw * kw * dt;
      Q[kIdxV + i][kIdxV + i] = sq_vrw + sq_asf;
      Q[kIdxBg + i][kIdxBg + i] = sq_bg;
      Q[kIdxBa + i][kIdxBa + i] = sq_ba;
    }
    Cov PP[kNx][kNx];
    matMulSym(Phi, P_, PP);           // Phi * P * Phi^T
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j)
        P_[i][j] = Cov(0.5) * (PP[i][j] + PP[j][i]) + Q[i][j];
    healthCheck();
  }

  // ----------------------------------------------------------- updates ----
  // GPS position + velocity fix (NED, m / m/s). Sequential scalar updates.
  // sig_h/sig_v/sig_vel: receiver-reported accuracies [m, m, m/s]; the config
  // values are the lower limits (0 -> use the config value).
  // age: time from the measurement to now [s]. The fix is compared with the
  // stored state of that time and the correction is applied to the state of now
  // (Larsen 1998, same method as PositiveEigen pe_eskf).
  // Returns false if the fix was rejected (bad number, or outside gate_sigma).
  bool updateGps(const Vec3& p_meas, const Vec3& v_meas, float sig_h = 0.0f,
                 float sig_v = 0.0f, float sig_vel = 0.0f, float age = 0.0f) {
    if (!initialized_ || !finite(p_meas) || !finite(v_meas)) return false;
    const Hist h = histAt(age);
    const Vec3 rp = p_meas - h.p;
    const Vec3 rv = v_meas - h.v;
    const float sv = fmaxf(sig_vel, cfg_.r_gps_vel);
    float sp[3];
    for (int i = 0; i < 3; ++i) sp[i] = fmaxf(i < 2 ? sig_h : sig_v, cfg_.r_gps_pos);

    // Outlier gate on the whole fix. After max_reject rejections in a row the
    // filter is more likely wrong than the GPS: reopen position and velocity.
    if (cfg_.gate_sigma > 0.0f) {
      bool bad = false;
      const float g2 = cfg_.gate_sigma * cfg_.gate_sigma;
      for (int i = 0; i < 3; ++i) {
        const float a = pick(rp, i), b = pick(rv, i);
        if (a * a > g2 * (P_[kIdxP + i][kIdxP + i] + sp[i] * sp[i])) bad = true;
        if (b * b > g2 * (P_[kIdxV + i][kIdxV + i] + sv * sv)) bad = true;
      }
      if (bad) {
        ++n_gps_rejected_;
        if (++reject_run_ < cfg_.max_reject) return false;
        for (int i = kIdxV; i < kIdxP + 3; ++i)
          for (int j = 0; j < kNx; ++j) P_[i][j] = P_[j][i] = 0;
        for (int i = 0; i < 3; ++i) {
          const float a = pick(rp, i), b = pick(rv, i);
          P_[kIdxP + i][kIdxP + i] = cfg_.p0_pos * cfg_.p0_pos + a * a;
          P_[kIdxV + i][kIdxV + i] = cfg_.p0_vel * cfg_.p0_vel + b * b;
        }
      }
    }
    reject_run_ = 0;
    gps_seen_ = true;
    for (int i = 0; i < 3; ++i) {
      // position residual: H = e_{p_i}
      float H[kNx];
      memset(H, 0, sizeof(H));
      H[kIdxP + i] = 1.0f;
      scalarUpdate(H, pick(rp, i), sp[i] * sp[i]);
      // velocity residual: H = e_{v_i}
      memset(H, 0, sizeof(H));
      H[kIdxV + i] = 1.0f;
      scalarUpdate(H, pick(rv, i), sv * sv);
    }
    inject();
    return true;
  }

  // Magnetometer update, used as a HEADING measurement only.
  // mag_body: calibrated field, body frame (any unit). decl: declination [rad,
  // +east]. The field is rotated to NED with the current attitude; the angle of
  // its horizontal part must equal the declination. The difference is the yaw
  // error about NED Down. Field strength and inclination are not used, because
  // an error in either one would otherwise be absorbed as a false tilt.
  void updateMag(const Vec3& mag_body, float decl) {
    if (!initialized_ || !finite(mag_body)) return;
    const Vec3 m = qRotate(q_, mag_body);
    const float mh2 = m.x * m.x + m.y * m.y;
    // Near-vertical field (dip > ~84 deg) or no field: heading not observable.
    if (mh2 <= 0.01f * dot(m, m)) return;
    const float r = wrapPi(decl - atan2f(m.y, m.x));
    have_yaw_ = true;
    // dtheta_ned = R * dtheta_body, so H = row 3 of R.
    float H[kNx];
    memset(H, 0, sizeof(H));
    for (int b = 0; b < 3; ++b) H[kIdxTh + b] = Rmat(q_, 2, b);
    scalarUpdate(H, r, cfg_.r_yaw * cfg_.r_yaw);
    inject();
  }

  // Apply error-state estimate to nominal state, then reset dx to zero.
  void inject() {
    q_ = qNormalize(qMul(q_, qFromRotVec(v3(dx_[kIdxTh], dx_[kIdxTh + 1], dx_[kIdxTh + 2]))));
    v_ = v_ + v3(dx_[kIdxV], dx_[kIdxV + 1], dx_[kIdxV + 2]);
    p_ = p_ + v3(dx_[kIdxP], dx_[kIdxP + 1], dx_[kIdxP + 2]);
    // Move the stored states too, so the next late fix is not corrected twice.
    for (int i = 0; i < hist_n_; ++i) {
      hist_[i].v = hist_[i].v + v3(dx_[kIdxV], dx_[kIdxV + 1], dx_[kIdxV + 2]);
      hist_[i].p = hist_[i].p + v3(dx_[kIdxP], dx_[kIdxP + 1], dx_[kIdxP + 2]);
    }
    bg_ = bg_ + v3(dx_[kIdxBg], dx_[kIdxBg + 1], dx_[kIdxBg + 2]);
    ba_ = ba_ + v3(dx_[kIdxBa], dx_[kIdxBa + 1], dx_[kIdxBa + 2]);
    memset(dx_, 0, sizeof(dx_));
  }

 private:
  // History of the GPS ANTENNA position and velocity, newest at hist_head_.
  struct Hist { uint32_t t_us; Vec3 p, v; };
  static constexpr int kHistN = 64;   // 320 ms at 200 Hz

  void pushHist(float dt) {
    t_us_ += (uint32_t)(dt * 1e6f + 0.5f);
    hist_head_ = (hist_head_ + 1) % kHistN;
    if (hist_n_ < kHistN) ++hist_n_;
    else hist_n_ = kHistN;
    hist_[hist_head_] = {t_us_, p_ + qRotate(q_, cfg_.gps_lever),
                         v_ + qRotate(q_, cross(w_, cfg_.gps_lever))};
  }
  // Newest stored state that is at least `age` old (else the oldest one).
  Hist histAt(float age) const {
    if (hist_n_ == 0) return {t_us_, p_ + qRotate(q_, cfg_.gps_lever), v_};
    const uint32_t a = (uint32_t)(fmaxf(age, 0.0f) * 1e6f);
    int k = hist_head_;
    for (int n = 1; n < hist_n_ && (uint32_t)(t_us_ - hist_[k].t_us) + 2500u < a; ++n)
      k = (k + kHistN - 1) % kHistN;
    return hist_[k];
  }

  static bool finite(const Vec3& v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
  }
  void healthCheck() {
    for (int i = 0; i < kNx; ++i)
      if (!(P_[i][i] > 0) || !isfinite((float)P_[i][i])) {
        resetCov();
        ++n_health_;
        return;
      }
  }
  float yawVar() const {
    float s = 0.0f;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) s += Rmat(q_, 2, i) * (float)P_[i][j] * Rmat(q_, 2, j);
    return s;
  }

  static float pick(const Vec3& v, int i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }

  // One scalar measurement update. `residual` is measurement minus NOMINAL
  // state; the part already explained by earlier scalar updates of the same
  // batch (H*dx_) is removed here, as sequential updates require. Joseph-stable covariance update.
  void scalarUpdate(const float* H, float residual, float R) {
    // p_h = P * H^T 
    Cov p_h[kNx];
    for (int i = 0; i < kNx; ++i) {
      Cov s = 0;
      for (int j = 0; j < kNx; ++j) s += P_[i][j] * H[j];
      p_h[i] = s;
    }
    Cov S = 0;
    for (int i = 0; i < kNx; ++i) S += H[i] * p_h[i];
    S += R;
    if (S <= 1e-18) return;  // degenerate; skip
    Cov K[kNx];
    for (int i = 0; i < kNx; ++i) K[i] = p_h[i] / S;
    for (int i = 0; i < kNx; ++i) residual -= H[i] * dx_[i];
    // dx += K * residual
    for (int i = 0; i < kNx; ++i) dx_[i] += static_cast<float>(K[i] * residual);
    // P <- (I - K H) P (I - K H)^T + K R K^T
    //   = P - K p_h^T - p_h K^T + (P_ii + R) K K^T   [H selects via p_h]
    Cov Pii = 0;
    for (int i = 0; i < kNx; ++i) Pii += H[i] * p_h[i];
    const Cov krkr = Pii + R;
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j)
        P_[i][j] = P_[i][j] - K[i] * p_h[j] - p_h[i] * K[j] + krkr * K[i] * K[j];
    for (int i = 0; i < kNx; ++i)
      for (int j = i + 1; j < kNx; ++j)
        P_[i][j] = P_[j][i] = Cov(0.5) * (P_[i][j] + P_[j][i]);
  }

  // Initial attitude from resting specific force + measured body field.
  // accel: body-frame specific force at rest (~[0,0,-g] when level).
  // mag_body: measured field in body frame (any magnitude); its horizontal part
  // points `decl` rad east of true north.
  static Quat qFromAccelMag(const Vec3& accel, const Vec3& mag_body,
                            float decl) {
    const float n = norm(accel);
    if (n < 1e-6f) return qIdentity();
    // Gravity direction in body frame: g_b = -accel/|accel| (~[0,0,1] level).
    const Vec3 g_b = accel * (-1.0f / n);
    const float pitch = -asinf(clampf(g_b.x, -1.0f, 1.0f));
    const float roll = atan2f(g_b.y, g_b.z);
    // Tilt-compensated yaw: with T = Ry(pitch) Rx(roll),
    //   T m_b = Rz(-yaw) m_ned  =>  yaw = decl + atan2(-(T m_b).y, (T m_b).x).
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cr = cosf(roll), sr = sinf(roll);
    // Rx(roll) then Ry(pitch):
    const float tx = mag_body.x;
    const float ty = cr * mag_body.y - sr * mag_body.z;
    const float tz = sr * mag_body.y + cr * mag_body.z;
    const float vx = cp * tx + sp * tz;
    const float vy = ty;  // Ry leaves y unchanged
    float yaw = 0.0f;
    const float hx = vx, hy = vy;
    if (hx * hx + hy * hy > 1e-18f) yaw = wrapPi(decl + atan2f(-hy, hx));
    return quatFromEuler(roll, pitch, yaw);
  }

  // P <- Phi P Phi^T. Phi has 45 nonzeros of 225, so zero terms are skipped.
  static void matMulSym(const Cov Phi[kNx][kNx], const Cov P[kNx][kNx],
                        Cov out[kNx][kNx]) {
    Cov TP[kNx][kNx];  // Phi^T
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) TP[i][j] = Phi[j][i];
    Cov A[kNx][kNx];  // Phi * P
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) {
        Cov s = 0;
        for (int k = 0; k < kNx; ++k)
          if (Phi[i][k] != 0) s += Phi[i][k] * P[k][j];
        A[i][j] = s;
      }
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) {
        Cov s = 0;
        for (int k = 0; k < kNx; ++k)
          if (TP[k][j] != 0) s += A[i][k] * TP[k][j];
        out[i][j] = s;
      }
  }

  EskfConfig cfg_;
  Quat q_ = qIdentity();
  Vec3 v_ = v3(0, 0, 0);
  Vec3 p_ = v3(0, 0, 0);
  Vec3 bg_ = v3(0, 0, 0);
  Vec3 ba_ = v3(0, 0, 0);
  Vec3 w_ = v3(0, 0, 0);
  Vec3 a_ned_ = v3(0, 0, 0);
  float dx_[kNx] = {};
  Cov P_[kNx][kNx] = {};
  Hist hist_[kHistN];
  int hist_n_ = 0, hist_head_ = 0;
  uint32_t t_us_ = 0;
  int reject_run_ = 0;
  uint32_t n_gps_rejected_ = 0, n_health_ = 0;
  bool have_yaw_ = false;
  bool initialized_ = false;
  bool gps_seen_ = false;
};

}  // namespace eskf

