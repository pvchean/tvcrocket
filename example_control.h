// SPDX-License-Identifier: MIT
// ============================================================================
// example_control.h — EXAMPLE flight controller for landingrocket.
//
// >>> THIS FILE IS THE REPLACEABLE PART. <<<
// It wraps the validated tvdrone cascade controller (position/altitude ->
// attitude -> body-rate PID + static priority allocator; see
// docs/control-algorithms-report.md). To fly a different algorithm, replace
// this class (or this file) and keep the contract below — landingrocket.ino
// depends ONLY on it:
//
//   INPUT   landing::EstState    — one estimated-state snapshot per cycle:
//             q (attitude, body->NED), p_ned, v_ned, w_body (bias-corrected)
//   OUTPUT  landing::EffectorCmd — total thrust [N], two gimbal angles [rad],
//             two rotor speeds [rad/s]
//   CALLS   begin() once when armed; update(est, p_sp, yaw_sp, dt) every
//           control cycle (200 Hz, dt = 0.005 s).
//
// Everything the example needs is header-only and lives in this folder.
// ============================================================================
#pragma once

#include "eskf_math.h"
#include "control_config.h"
#include "cascade_controller.h"

namespace landing {

// Estimator output consumed by the controller (filled in by landingrocket.ino).
struct EstState {
  eskf::Quat q;       // attitude quaternion, body -> NED (Hamilton, scalar-first)
  eskf::Vec3 p_ned;   // position [m, NED]
  eskf::Vec3 v_ned;   // velocity [m/s, NED]
  eskf::Vec3 w_body;  // body rates [rad/s] (bias-corrected)
};

// Effector commands produced by the controller (consumed by writeEffectors()
// in landingrocket.ino).
struct EffectorCmd {
  float thrust = 0.0f;       // N, commanded total thrust
  float gimbal_pitch = 0.0f; // rad, commanded gimbal pitch angle
  float gimbal_roll = 0.0f;  // rad, commanded gimbal roll angle
  float rotor_w1 = 0.0f;     // rad/s, rotor 1 speed command
  float rotor_w2 = 0.0f;     // rad/s, rotor 2 speed command
};

// ----------------------------------------------------- example controller ---
// Hover / position hold via the tvdrone cascade (control_core/*): validated
// in the host simulation (docs/control-simulation-report.md, Phase 0 PASS)
// against the true state; here it runs on ESKF estimates. Vehicle params and
// gains are the shipped placeholders (control_config.h) — system-ID before
// real flight.
class ExampleControl {
 public:
  // (Re)start the controller: cold integrators, mass estimate = nominal.
  void begin() { ctrl_.reset(); }

  // One control cycle. p_sp: desired position [m, NED]; yaw_sp: desired yaw
  // [rad]. Returns effector commands.
  EffectorCmd update(const EstState& est, const eskf::Vec3& p_sp,
                     float yaw_sp, float dt) {
    ctrl::CtrlState st;
    st.q = est.q;
    st.w_body = est.w_body;
    st.p_ned = est.p_ned;
    st.v_ned = est.v_ned;
    const ctrl::AllocCmd& a = ctrl_.update(st, p_sp, yaw_sp, dt);
    EffectorCmd out;
    out.thrust = a.t_cmd;
    out.gimbal_pitch = a.d_pitch;
    out.gimbal_roll = a.d_roll;
    out.rotor_w1 = a.w1_cmd;
    out.rotor_w2 = a.w2_cmd;
    return out;
  }

  float mHat() const { return ctrl_.m_hat(); }  // kg, mass estimate (telemetry)

 private:
  ctrl::CtrlConfig cfg_;                 // tuned defaults + vehicle model
  ctrl::CascadeController ctrl_{cfg_};  // the example algorithm
};

}  // namespace landing
