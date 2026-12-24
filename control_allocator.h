// SPDX-License-Identifier: MIT
// ============================================================================
// control_allocator.h — static priority-based control allocation for tvdrone
// (control-algorithms-report §3.3, §8.1, §8.2 items 4-6).
//
// Maps virtual commands to physical effectors:
//   - tilt:   delta_p = asin(M_y / (T_ref L)),  delta_r = asin(-M_x / (T_ref L))
//             (exact form of the linearized T*L*sin(delta) moments; T_ref is
//             the hover-thrust estimate m_hat*g so the command is independent
//             of the thrust actually available this cycle).
//   - vertical: T = F_z_req / (cos delta_p * cos delta_r)  — cos-delta thrust
//             loss compensation (§8.2.5).
//   - yaw:    dQ from M_z; rotor speeds from the thrust square-law inverse
//             w1,2 = sqrt(T/(2 kt) +/- dQ/(2 kq))  (§8.2.4 linearization).
//   - limits: |delta| <= d_max, |ddelta| <= d_max_rate (cmd rate limit),
//             T in [t_min, t_max], w in [w_min, w_max].
//
// Priority (§8.1): attitude > altitude > yaw.
//   - The tilt angles are computed from moment demands and clamped on their
//     own authority (attitude never yields).
//   - If F_z_req needs more thrust than t_max, altitude yields (T clamped).
//   - If a rotor speed saturates, the achievable dQ shrinks first (yaw yields
//     last); achieved T/dQ are reported back so the cascade can feed the
//     thrust error forward (§8.2.6) and anti-windup can act.
// ============================================================================
#pragma once

#include "eskf_math.h"
#include "control_config.h"

namespace ctrl {

struct AllocCmd {
  float t_cmd = 0.0f;      // N, commanded total thrust (pre-rotor-lag)
  float d_pitch = 0.0f;    // rad, commanded gimbal pitch angle
  float d_roll = 0.0f;     // rad, commanded gimbal roll angle
  float w1_cmd = 0.0f;     // rad/s, rotor 1 speed command
  float w2_cmd = 0.0f;     // rad/s, rotor 2 speed command
  float t_ach = 0.0f;      // N, thrust actually achievable after w clamps
  float dq_ach = 0.0f;     // N m, yaw moment actually achievable after clamps
  bool t_sat = false;      // thrust clamp active
  bool d_sat = false;      // gimbal angle/rate clamp active
  bool w_sat = false;      // rotor speed clamp active
};

class Allocator {
 public:
  explicit Allocator(const CtrlConfig& cfg) : cfg_(cfg) {}

  void reset() {
    dp_prev_ = 0.0f;
    dr_prev_ = 0.0f;
  }

  // m_z is the yaw moment command (dQ). f_z_req is the required vertical
  // (up-positive) force in N, already mass-compensated by the caller.
  AllocCmd update(float m_x, float m_y, float m_z, float f_z_req,
                  float m_hat, float dt) {
    const VehicleParams& V = cfg_.veh;
    const ActuatorLimits& A = cfg_.act;
    AllocCmd out;

    // --- tilt angles from moment demands (attitude: highest priority) -----
    const float t_ref = m_hat * eskf::kGravity;
    const float inv_tl = 1.0f / (t_ref * V.L);
    float dp = asinClamp(m_y * inv_tl);
    float dr = asinClamp(-m_x * inv_tl);

    // Angle clamp + command rate limit.
    dp = eskf::clampf(dp, -A.d_max, A.d_max);
    dr = eskf::clampf(dr, -A.d_max, A.d_max);
    const float dmax_step = A.d_max_rate * dt;
    dp = eskf::clampf(dp, dp_prev_ - dmax_step, dp_prev_ + dmax_step);
    dr = eskf::clampf(dr, dr_prev_ - dmax_step, dr_prev_ + dmax_step);
    const float dp_un = eskf::clampf(m_y * inv_tl, -A.d_max, A.d_max);
    const float dr_un = eskf::clampf(-m_x * inv_tl, -A.d_max, A.d_max);
    out.d_sat = (dp != dp_un || dr != dr_un);
    dp_prev_ = dp;
    dr_prev_ = dr;
    out.d_pitch = dp;
    out.d_roll = dr;

    // --- vertical: cos-delta compensation, altitude priority --------------
    const float cd = cosf(dp) * cosf(dr);
    float t = f_z_req / (cd > 0.2f ? cd : 0.2f);  // guard deep tilt
    out.t_sat = (t < A.t_min || t > A.t_max);
    t = eskf::clampf(t, A.t_min, A.t_max);
    out.t_cmd = t;

    // --- yaw: square-law inverse, rotor clamps (yaw: lowest priority) -----
    const float dq = eskf::clampf(m_z, -A.dq_max, A.dq_max);
    const float s1 = t / (2.0f * V.kt) + dq / (2.0f * V.kq);
    const float s2 = t / (2.0f * V.kt) - dq / (2.0f * V.kq);
    float w1 = s1 > 0.0f ? sqrtf(s1) : 0.0f;
    float w2 = s2 > 0.0f ? sqrtf(s2) : 0.0f;
    out.w_sat = (w1 > A.w_max || w1 < A.w_min || w2 > A.w_max || w2 < A.w_min);
    w1 = eskf::clampf(w1, A.w_min, A.w_max);
    w2 = eskf::clampf(w2, A.w_min, A.w_max);
    out.w1_cmd = w1;
    out.w2_cmd = w2;

    // Achievable thrust / yaw moment after clamps (feedback to cascade).
    out.t_ach = V.kt * (w1 * w1 + w2 * w2);
    out.dq_ach = V.kq * (w1 * w1 - w2 * w2);
    return out;
  }

  float dp_prev() const { return dp_prev_; }
  float dr_prev() const { return dr_prev_; }

 private:
  // asin with the argument clamped to [-1, 1] (moment demand beyond the
  // T*L authority simply asks for the maximum tilt angle).
  static float asinClamp(float x) {
    return asinf(eskf::clampf(x, -1.0f, 1.0f));
  }

  CtrlConfig cfg_;
  float dp_prev_ = 0.0f;
  float dr_prev_ = 0.0f;
};

}  // namespace ctrl