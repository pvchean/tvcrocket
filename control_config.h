// SPDX-License-Identifier: MIT
// ============================================================================
// control_config.h — vehicle model, actuator limits, and tuned default gains
// for the tvdrone cascade controller (control-algorithms-report §8.1).
//
// VEHICLE ASSUMPTIONS (report §10 open questions unanswered; placeholders
// until system ID — Phase 1 bench work replaces these with measured values):
//   m    = 8 kg all-up (battery ~2 kg; burn changes m and J over flight).
//   L    = 0.45 m gimbal (propulsor) below CoM; z-body down, propulsor at +z.
//   J_t  = 1.2 kg m^2 transverse (long cylinder), J_z = 0.15 kg m^2 yaw.
//   Two coaxial contra-rotating rotors: T = k_t (w1^2 + w2^2),
//   dQ = k_q (w1^2 - w2^2). Hover: T = m g at w1 = w2 = w_hov.
//   Rotor first-order lag tau_m; gimbal first-order lag tau_g with
//   angle/rate saturation (report §2.3: servos 100-300 deg/s).
//
// GAIN SCHEDULE (§4.3/§8.1): rate-loop gains scale with estimated inertia
//   J_hat = J_nom * (m_hat / m_nom) (battery burn); attitude/position gains
//   act in acceleration space and are mass-normalized by the m_hat feedforward
//   and the allocation's T*L linearization, so they stay fixed. The gimbal-
//   angle schedule (cos delta loss, T*L authority) is handled exactly inside
//   the allocator (asin / cos-delta compensation) rather than by interpolation.
// ============================================================================
#pragma once

namespace ctrl {

struct VehicleParams {
  float m_nom = 8.0f;      // kg, nominal all-up mass
  float L = 0.45f;         // m, gimbal-to-CoM arm (thrust moment)
  float Jt_nom = 1.2f;     // kg m^2, nominal transverse inertia
  float Jz_nom = 0.15f;    // kg m^2, nominal yaw inertia
  float kt = 3.24e-3f;     // N/(rad/s)^2 per rotor
  float kq = 2.0e-4f;      // N m/(rad/s)^2 differential-torque coeff
  float tau_m = 0.05f;     // s, rotor first-order lag
  float tau_g = 0.015f;    // s, gimbal servo first-order lag
};

struct ActuatorLimits {
  float d_max = 0.349f;    // rad (~20 deg) gimbal angle clamp
  float d_max_rate = 3.49f;  // rad/s (~200 deg/s) gimbal rate clamp
  float t_min = 19.6f;     // N, min total thrust (w = 0.5 w_hov)
  float t_max = 121.6f;    // N, max total thrust (w = 1.25 w_hov)
  float w_min = 55.0f;     // rad/s per-rotor speed clamp
  float w_max = 137.0f;    // rad/s per-rotor speed clamp
  float dq_max = 3.0f;     // N m, yaw-moment (dQ) clamp
};

struct RateGains {   // body-rate loop: output = body moment (N m)
  // Gimbal authority is M_max = T L sin(d_max) ~ 12 N m at hover: any kp that
  // maps a sizeable rate error above M_max just slams delta to +/-d_max (a
  // relay), and the 200 deg/s servo traverse (~0.23 s full stroke) then
  // overshoots every reversal — sim showed a growing ~2.5 s tilt limit cycle
  // with kp = 110. Design rule (validated): kp ~ M_max/rate_max, so the
  // linear range |w_err| < M_max/kp spans up to the rate clamp (~1.05 rad/s):
  // 12/1.05 ~ 11.4 -> ship kp = 12.
  float kp = 12.0f;   // N m/(rad/s) -> crossover ~ kp/Jt ~ 1.6 Hz, linear to
                      // |w_err| < M_max/kp ~ 1.0 rad/s (no relay behavior)
  float ki = 0.0f;    // no trim needed at hover (no gravity moment in tilt)
  float kd = 0.15f;   // N m s/rad, filtered D-on-measurement (adds ~0.12 s
                      // effective damping; larger values fight the servo lag)
  float kd_tau = 0.02f;  // s, D filter (~8 Hz corner, clear of crossover)
};

struct AttGains {    // attitude loop: output = body-rate setpoint (rad/s)
  float kp = 6.0f;    // 1/s -> crossover ~ kp ~ 1 Hz. Achieved rate/att
                      // separation is only ~1.6x (rate ~1.6 Hz), short of the
                      // >=5x guideline -- a consequence of gimbal authority
                      // (raising rate kp re-enters the relay). Phase 1 retune
                      // item: gimbal-rate FF (algorithms-report 8.2.3).
  float ki = 0.8f;    // small I for gust bias (report §8.1 "optional")
  float i_lim = 0.3f; // rad/s integrator clamp (rate-setpoint authority)
};

struct PosGains {    // position/altitude loop: output = desired accel (m/s^2)
  float kp = 2.0f;    // 1/s^2 -> crossover ~ sqrt(kp) ~ 0.3 Hz (>= 3x below att)
  float kd = 2.8f;    // s^-1 velocity damping (zeta ~ 1.0)
  float ki = 0.0f;    // no I: mass hook + thrust FF carry steady-state load;
                      // I on pos error winds up through the tilt-lag chain and
                      // drives a growing ~5 s position oscillation (sim-tuned)
  float a_lim_h = 3.0f;   // m/s^2 horizontal accel command clamp
  float a_lim_v = 2.5f;   // m/s^2 vertical accel command clamp
};

struct YawGains {    // yaw loop: P on yaw err + D on yaw rate + small I -> dQ
  float kp = 54.0f;   // N m/rad -> omega_n = sqrt(kp/Jz) ~ 3 Hz
  float ki = 2.0f;    // N m/rad
  float kd = 5.1f;    // N m s/rad -> zeta ~ 0.9
};

struct CtrlConfig {
  VehicleParams veh;
  ActuatorLimits act;
  RateGains rate;
  AttGains att;
  PosGains pos;
  YawGains yaw;
  float rate_max = 1.05f;    // rad/s (~60 deg/s) tilt-rate setpoint clamp
  float yaw_rate_max = 1.57f;  // rad/s (~90 deg/s) yaw-rate clamp (advisory)
  float mass_est_tau = 2.0f;   // s, hover-throttle mass estimator time constant
  float mass_est_az_tau = 0.2f;  // s, LPF on true vertical accel (estimator gate)
  float tilt_small = 0.087f;  // rad (~5 deg): mass-estimator validity gate
};

}  // namespace ctrl