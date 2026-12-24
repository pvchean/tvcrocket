// SPDX-License-Identifier: MIT
// ============================================================================
// eskf_math.h — minimal portable math for the tvdrone ESKF (no dependencies
// beyond <math.h>). Shared by the Arduino sketch and the host simulation.
//
// Conventions
//  - Frames: NED (x North, y East, z Down); body (x fwd, y right, z down).
//  - Quaternions: Hamilton, scalar-first q = [w, x, y, z], unit norm.
//    Attitude quaternion q maps body -> NED:  v_ned = R(q) * v_body.
//  - Angles in rad/s and m/s unless noted; Euler angles are aerospace
//    ZYX (yaw-pitch-roll), extracted consistently with q (body->NED).
// ============================================================================
#pragma once

#include <math.h>
#include <string.h>

namespace eskf {

constexpr float kGravity   = 9.80665f;  // m/s^2 (NED: +g along z)
constexpr float kDeg2Rad   = 0.017453292519943295f;
constexpr float kRad2Deg   = 57.29577951308232f;
constexpr float kPi        = 3.14159265358979323846f;
constexpr float kTwoPi     = 6.28318530717958647692f;

// ---------------------------------------------------------------- scalars --
inline float wrapPi(float a) {  // -> [-pi, pi)
  a = fmodf(a + kPi, kTwoPi);
  if (a < 0.0f) a += kTwoPi;
  return a - kPi;
}

inline float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

// ------------------------------------------------------------------- Vec3 --
struct Vec3 { float x, y, z; };

inline Vec3 v3(float x, float y, float z) { return {x, y, z}; }

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(float s, Vec3 a) { return a * s; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }

inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y,
          a.z * b.x - a.x * b.z,
          a.x * b.y - a.y * b.x};
}

inline float norm(Vec3 a) { return sqrtf(dot(a, a)); }

inline Vec3 normalized(Vec3 a) {
  float n = norm(a);
  return n > 1e-9f ? a * (1.0f / n) : v3(0, 0, 0);
}

// ------------------------------------------------------------- Quaternions --
struct Quat { float w, x, y, z; };

inline Quat qIdentity() { return {1.0f, 0.0f, 0.0f, 0.0f}; }

inline Quat qMul(const Quat& a, const Quat& b) {
  return {
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

inline Quat qConj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat qNormalize(const Quat& q) {
  float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n < 1e-9f) return qIdentity();
  float inv = 1.0f / n;
  return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

// Rotate vector by quaternion: v' = q * v * q*  (i.e. R(q) * v)
inline Vec3 qRotate(const Quat& q, Vec3 v) {
  Vec3 qv = {q.x, q.y, q.z};
  Vec3 t = cross(qv, v) * 2.0f;
  return v + t * q.w + cross(qv, t);
}

// Integrate attitude: q_dot = 1/2 * q (x) [0, omega], omega in BODY frame.
// Exact quaternion exponential of the increment (reduces to first order for
// small |omega|*dt). dq must be NEAR-IDENTITY {1, ~0}: its scalar part is
// cos(|v|/2)->1, NOT 0 (a 0 scalar makes dq a pure quaternion and flips q by
// ~180 deg once normalized).
inline Quat qIntegrate(const Quat& q, Vec3 omega, float dt) {
  const float h = 0.5f * dt;
  const float vx = omega.x * h, vy = omega.y * h, vz = omega.z * h;
  const float sq = sqrtf(vx * vx + vy * vy + vz * vz);  // = |omega|*dt/2
  Quat dq;
  if (sq < 1e-12f) {
    dq = {1.0f, vx, vy, vz};  // first order (scalar ~ 1)
  } else {
    const float s = sinf(sq) / sq;
    dq = {cosf(sq), vx * s, vy * s, vz * s};
  }
  return qNormalize(qMul(q, dq));
}

// Quaternion from rotation vector (rad), small or large angle.
inline Quat qFromRotVec(Vec3 rv) {
  float ang = norm(rv);
  if (ang < 1e-9f) return qIdentity();
  Vec3 axis = rv * (1.0f / ang);
  float s = sinf(0.5f * ang);
  return {cosf(0.5f * ang), axis.x * s, axis.y * s, axis.z * s};
}

// Rotation matrix element R(q)[row][col] (body -> NED).
inline float Rmat(const Quat& q, int row, int col) {
  const float w = q.w, x = q.x, y = q.y, z = q.z;
  const float r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - w * z),
              r02 = 2 * (x * z + w * y);
  const float r10 = 2 * (x * y + w * z), r11 = 1 - 2 * (x * x + z * z),
              r12 = 2 * (y * z - w * x);
  const float r20 = 2 * (x * z - w * y), r21 = 2 * (y * z + w * x),
              r22 = 1 - 2 * (x * x + y * y);
  const float M[3][3] = {{r00, r01, r02}, {r10, r11, r12}, {r20, r21, r22}};
  return M[row][col];
}

// Aerospace ZYX Euler angles (yaw, pitch, roll) from body->NED quaternion.
// Returns {roll, pitch, yaw} in rad; yaw in [-pi, pi), pitch in [-pi/2, pi/2].
inline Vec3 eulerFromQuat(const Quat& q) {
  const float w = q.w, x = q.x, y = q.y, z = q.z;
  // roll (x)
  const float sinr_cosp = 2.0f * (w * x + y * z);
  const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  const float roll = atan2f(sinr_cosp, cosr_cosp);
  // pitch (y)
  const float sinp = 2.0f * (w * y - z * x);
  const float pitch = asinf(clampf(sinp, -1.0f, 1.0f));
  // yaw (z)
  const float siny_cosp = 2.0f * (w * z + x * y);
  const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  const float yaw = atan2f(siny_cosp, cosy_cosp);
  return v3(roll, pitch, yaw);
}

// Quaternion from aerospace ZYX Euler angles: q = qz(yaw) (x) qy(pitch) (x) qx(roll).
inline Quat quatFromEuler(float roll, float pitch, float yaw) {
  const float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
  const float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
  const float cy = cosf(0.5f * yaw), sy = sinf(0.5f * yaw);
  Quat qx = {cr, sr, 0.0f, 0.0f};
  Quat qy = {cp, 0.0f, sp, 0.0f};
  Quat qz = {cy, 0.0f, 0.0f, sy};
  return qMul(qMul(qz, qy), qx);
}

}  // namespace eskf
