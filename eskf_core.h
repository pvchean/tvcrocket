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
// Numerics: states/residuals are float32; the covariance matrix and all
// covariance arithmetic are double-precision (float32 loses PSD-ness once P
// approaches its steady-state floor — see the P_ member note below).
// ============================================================================
#pragma once

#include "eskf_math.h"
#include <string.h>

namespace eskf {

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
    // P0 = block-diagonal
    double P[kNx][kNx];
    memset(P, 0, sizeof(P));
    diag(P, cfg_.p0_att * cfg_.p0_att);
    for (int i = 0; i < 3; ++i) {
      P[kIdxV + i][kIdxV + i] = cfg_.p0_vel * cfg_.p0_vel;
      P[kIdxP + i][kIdxP + i] = cfg_.p0_pos * cfg_.p0_pos;
      P[kIdxBg + i][kIdxBg + i] = cfg_.p0_bg * cfg_.p0_bg;
      P[kIdxBa + i][kIdxBa + i] = cfg_.p0_ba * cfg_.p0_ba;
    }
    memcpy(P_, P, sizeof(P_));
    initialized_ = true;
    gps_seen_ = false;
  }

  bool initialized() const { return initialized_; }
  bool hasGps() const { return gps_seen_; }

  // ------------------------------------------------------------- access --
  Quat attitude() const { return q_; }
  Vec3 velocity() const { return v_; }
  Vec3 position() const { return p_; }
  Vec3 gyroBias() const { return bg_; }
  Vec3 accelBias() const { return ba_; }
  const double (&cov())[kNx][kNx] { return P_; }

  // ---------------------------------------------------------- prediction --
  // One IMU sample: gyro (rad/s, body), accel (m/s^2 specific force, body).
  void predict(const Vec3& gyro_raw, const Vec3& accel_raw, float dt) {
    if (!initialized_ || dt <= 0.0f) return;
    const Vec3 wg = gyro_raw - bg_;            // bias-corrected rates
    const Vec3 wa = accel_raw - ba_;           // bias-corrected specific force

    // --- nominal state propagation ---
    q_ = qNormalize(qIntegrate(q_, wg, dt));
    const Vec3 g_ned = v3(0.0f, 0.0f, kGravity);
    v_ = v_ + (qRotate(q_, wa) + g_ned) * dt;  // NED: +g along z
    p_ = p_ + v_ * dt;

    // --- error-state transition matrix Phi = I + F*dt (first order) ---
    // F blocks:
    //   dth: -[wg]x dth - dbg
    //   dv : -R [wa]x dth - R dba
    //   dp :  dv
    double F[kNx][kNx];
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
    double Phi[kNx][kNx];
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j)
        Phi[i][j] = (i == j ? 1.0f : 0.0f) + F[i][j] * dt;

    // P <- Phi P Phi^T + Q ; Q = blkdiag(arw^2, vrw^2, 0, bg_rw^2, ba_rw^2)*dt
    double Q[kNx][kNx];
    memset(Q, 0, sizeof(Q));
    const float sq_arw = cfg_.arw * cfg_.arw * dt;
    const float sq_vrw = cfg_.vrw * cfg_.vrw * dt;
    const float sq_bg = cfg_.bg_rw * cfg_.bg_rw * dt;
    const float sq_ba = cfg_.ba_rw * cfg_.ba_rw * dt;
    for (int i = 0; i < 3; ++i) {
      Q[kIdxTh + i][kIdxTh + i] = sq_arw;
      Q[kIdxV + i][kIdxV + i] = sq_vrw;
      Q[kIdxBg + i][kIdxBg + i] = sq_bg;
      Q[kIdxBa + i][kIdxBa + i] = sq_ba;
    }
    double PP[kNx][kNx];
    matMulSym(Phi, P_, PP);           // Phi * P * Phi^T
    double Pn[kNx][kNx];
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) Pn[i][j] = PP[i][j] + Q[i][j];
    memcpy(P_, Pn, sizeof(P_));
  }

  // ----------------------------------------------------------- updates ----
  // GPS position + velocity fix (NED, m / m/s). Sequential scalar updates.
  // sig_h/sig_v/sig_vel: receiver-reported accuracies [m, m, m/s]; the config
  // values are the lower limits (0 -> use the config value).
  void updateGps(const Vec3& p_meas, const Vec3& v_meas, float sig_h = 0.0f,
                 float sig_v = 0.0f, float sig_vel = 0.0f) {
    if (!initialized_) return;
    gps_seen_ = true;
    const Vec3 rp = p_meas - p_;
    const Vec3 rv = v_meas - v_;
    const float sv = fmaxf(sig_vel, cfg_.r_gps_vel);
    for (int i = 0; i < 3; ++i) {
      const float sp = fmaxf(i < 2 ? sig_h : sig_v, cfg_.r_gps_pos);
      // position residual: H = e_{p_i}
      float H[kNx];
      memset(H, 0, sizeof(H));
      H[kIdxP + i] = 1.0f;
      scalarUpdate(H, pick(rp, i), sp * sp);
      // velocity residual: H = e_{v_i}
      memset(H, 0, sizeof(H));
      H[kIdxV + i] = 1.0f;
      scalarUpdate(H, pick(rv, i), sv * sv);
    }
    inject();
  }

  // Magnetometer update, used as a HEADING measurement only.
  // mag_body: calibrated field, body frame (any unit). decl: declination [rad,
  // +east]. The field is rotated to NED with the current attitude; the angle of
  // its horizontal part must equal the declination. The difference is the yaw
  // error about NED Down. Field strength and inclination are not used, because
  // an error in either one would otherwise be absorbed as a false tilt.
  void updateMag(const Vec3& mag_body, float decl) {
    if (!initialized_) return;
    const Vec3 m = qRotate(q_, mag_body);
    const float mh2 = m.x * m.x + m.y * m.y;
    // Near-vertical field (dip > ~84 deg) or no field: heading not observable.
    if (mh2 <= 0.01f * dot(m, m)) return;
    const float r = wrapPi(decl - atan2f(m.y, m.x));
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
    bg_ = bg_ + v3(dx_[kIdxBg], dx_[kIdxBg + 1], dx_[kIdxBg + 2]);
    ba_ = ba_ + v3(dx_[kIdxBa], dx_[kIdxBa + 1], dx_[kIdxBa + 2]);
    memset(dx_, 0, sizeof(dx_));
  }

 private:
  static float pick(const Vec3& v, int i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }

  // One scalar measurement update. `residual` is measurement minus NOMINAL
  // state; the part already explained by earlier scalar updates of the same
  // batch (H*dx_) is removed here, as sequential updates require. Joseph-stable covariance update.
  void scalarUpdate(const float* H, float residual, float R) {
    // p_h = P * H^T  (covariance math in double; see P_ member note)
    double p_h[kNx];
    for (int i = 0; i < kNx; ++i) {
      double s = 0.0;
      for (int j = 0; j < kNx; ++j) s += P_[i][j] * H[j];
      p_h[i] = s;
    }
    double S = 0.0;
    for (int i = 0; i < kNx; ++i) S += H[i] * p_h[i];
    S += R;
    if (S <= 1e-18) return;  // degenerate; skip
    double K[kNx];
    for (int i = 0; i < kNx; ++i) K[i] = p_h[i] / S;
    for (int i = 0; i < kNx; ++i) residual -= H[i] * dx_[i];
    // dx += K * residual
    for (int i = 0; i < kNx; ++i) dx_[i] += static_cast<float>(K[i] * residual);
    // P <- (I - K H) P (I - K H)^T + K R K^T
    //   = P - K p_h^T - p_h K^T + (P_ii + R) K K^T   [H selects via p_h]
    double Pii = 0.0;
    for (int i = 0; i < kNx; ++i) Pii += H[i] * p_h[i];
    const double krkr = Pii + R;
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j)
        P_[i][j] = P_[i][j] - K[i] * p_h[j] - p_h[i] * K[j] + krkr * K[i] * K[j];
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

  // P <- Phi P Phi^T. Phi has 45 nonzeros of 225, so zero terms are skipped:
  // double arithmetic is software-emulated on the ESP32 and the dense product
  // is too slow for 200 Hz.
  static void matMulSym(const double Phi[kNx][kNx], const double P[kNx][kNx],
                        double out[kNx][kNx]) {
    double TP[kNx][kNx];  // Phi^T
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) TP[i][j] = Phi[j][i];
    double A[kNx][kNx];  // Phi * P
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) {
        double s = 0.0;
        for (int k = 0; k < kNx; ++k)
          if (Phi[i][k] != 0.0) s += Phi[i][k] * P[k][j];
        A[i][j] = s;
      }
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) {
        double s = 0.0;
        for (int k = 0; k < kNx; ++k)
          if (TP[k][j] != 0.0) s += A[i][k] * TP[k][j];
        out[i][j] = s;
      }
  }

  static void diag(double P[kNx][kNx], double v) {
    for (int i = 0; i < kNx; ++i) P[i][i] = v;
  }

  EskfConfig cfg_;
  Quat q_ = qIdentity();
  Vec3 v_ = v3(0, 0, 0);
  Vec3 p_ = v3(0, 0, 0);
  Vec3 bg_ = v3(0, 0, 0);
  Vec3 ba_ = v3(0, 0, 0);
  float dx_[kNx];
  // Covariance is stored and computed in double: in float32 the Phi*P*Phi^T
  // and Joseph-update terms catastrophically cancel once P approaches its
  // steady-state floor (~1e-4), driving diagonals negative and diverging the
  // filter (root-caused via a double-precision A/B run, Dec 2026).
  double P_[kNx][kNx];
  bool initialized_ = false;
  bool gps_seen_ = false;
};

}  // namespace eskf

