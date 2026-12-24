// SPDX-License-Identifier: MIT
// ============================================================================
// cascade_controller.h — three-loop cascade for tvdrone (control-algorithms-
// report §3, §4.2/§4.3, §8.1): position/altitude -> attitude -> body rates,
// plus a yaw PID commanding dQ directly (§8.1 "Yaw | PID on dQ"), the static
// priority allocator (§3.3), and the vehicle-specific feedforwards of §8.2.
//
// Signal flow (one cycle, dt = inner-loop period):
//   pos/alt PID (P on position error; D-on-measurement gives velocity
//   damping) -> desired accel a_cmd (NED)
//     horizontal: tilt setpoints theta_cmd = -atan(ax/g), phi_cmd = +atan(ay/g)
//                 (tilt -> translation, quadrotor-style §2.2; exact with the
//                 allocator's cos-delta vertical compensation)
//     vertical:   f_z_req = m_hat (g - a_z) + thrust FF  (hover FF from mass)
//   attitude PID (P + integrator-limited I on Euler error) -> rate setpoints
//     (output clamped to +-rate_max)
//   rate PID (P + filtered D-on-measurement) -> body moments; kp/kd scaled by
//     the inertia-ratio mass hook (J_hat = J_nom m_hat/m_nom, §4.3)
//   yaw PID (P + I + D-on-measurement) -> dQ moment
//   Allocator: F/M -> T, delta_pitch, delta_roll, w1, w2 with cos-delta comp.,
//     square-law inverse, angle/rate/thrust/speed clamps, priority
//     attitude > altitude > yaw (control_allocator.h).
//
// Feedforwards (§8.2):
//   4. square-law linearization -> inside the allocator (w = sqrt(T/2kt ...)).
//   5. cos-delta compensation -> inside the allocator; the vertical channel
//      also uses the commanded cos-delta for its thrust-feasible accel clamp.
//   6. dQ -> dT cross-feedforward: the exact square-law inverse preserves T
//      under dQ; only the rotor clamps break that. The allocator's achieved T
//      is fed back as a vertical-force bias so the altitude channel commands
//      against real propulsor capability instead of integrating into a
//      saturated actuator.
//   7. mass hook: hover-throttle mass estimate, gated on small tilt,
//      unsaturated thrust, and TRUE quasi-static flight (LPF'd vertical
//      accel ~ 0, vertical rate ~ 0) — NOT on the commanded accel, which
//      stays nonzero under steady mass error and would deadlock the gate;
//      LPF'd with mass_est_tau; scales the rate/yaw gains (J_hat/J_nom)
//      and the hover FF / mass normalization.
//
// Anti-windup (§8.2.1): conditional integration (pid.h) on every integrator
// plus output clamps; the vertical PID's limits are the thrust-feasible accel
// range [g - t_max cd/m_hat, g - t_min cd/m_hat] each cycle, so thrust
// saturation pins the output and stops integration.
//
// Conventions: eskf_math.h (NED, Hamilton scalar-first q body->NED, aerospace
// ZYX Euler). States float32. Bending-mode notch (§8.2.2) deferred until modal
// ID; rate-loop bandwidth capped conservatively instead (control_config.h).
// ============================================================================
#pragma once

#include "eskf_math.h"
#include "control_config.h"
#include "control_allocator.h"
#include "pid.h"

namespace ctrl {

// Controller view of the vehicle state (ESKF output in firmware; TRUE state in
// the host sim — ESKF-in-the-loop integration deliberately deferred, §9).
struct CtrlState {
  eskf::Quat q;       // attitude, body -> NED
  eskf::Vec3 w_body;  // body rates [rad/s] (x = roll p, y = pitch q, z = yaw r)
  eskf::Vec3 p_ned;   // position [m]
  eskf::Vec3 v_ned;   // velocity [m/s]
};

// Per-cycle observability for the sim / telemetry.
struct CtrlDiag {
  float m_hat = 0.0f;           // kg, mass estimate
  float a_cmd[3] = {0, 0, 0};   // m/s^2, desired accel (NED) after FF/clamps
  float tilt_cmd[2] = {0, 0};   // rad, {pitch, roll} tilt setpoints
  float rate_sp[2] = {0, 0};    // rad/s, tilt rate setpoints {pitch, roll}
  float mom[3] = {0, 0, 0};     // N m, commanded moments {x, y, z = dQ}
  AllocCmd alloc;               // allocator output this cycle
  bool mass_est_active = false; // mass-estimator gate open this cycle
};

// ------------------------------------------------------------- controller ---
class CascadeController {
 public:
  explicit CascadeController(const CtrlConfig& cfg) : cfg_(cfg), alloc_(cfg) {
    configure();
    reset();
  }

  void reset() {
    pid_px_.reset();
    pid_py_.reset();
    pid_pz_.reset();
    pid_att_theta_.reset();
    pid_att_phi_.reset();
    pid_rate_p_.reset();
    pid_rate_q_.reset();
    pid_yaw_.reset();
    alloc_.reset();
    m_hat_ = cfg_.veh.m_nom;
    thrust_ff_ = 0.0f;
    az_filt_ = 0.0f;
    diag_ = CtrlDiag{};
    diag_.m_hat = m_hat_;
    prev_ = Prev{};
  }

  // One cascade cycle. p_sp: desired position [m, NED]; yaw_sp: desired yaw
  // [rad]. Returns the allocator command (T, gimbal angles, rotor speeds);
  // per-cycle internals via diag().
  const AllocCmd& update(const CtrlState& st, const eskf::Vec3& p_sp,
                         float yaw_sp, float dt);

  float m_hat() const { return m_hat_; }
  const CtrlDiag& diag() const { return diag_; }

 private:
  // Previous-cycle quantities the feedforwards/clamps consume (one-cycle
  // delay, negligible at the inner-loop rate).
  struct Prev {
    AllocCmd alloc;   // last allocator output (t_cmd, t_ach, d_pitch, d_roll)
    float vz = 0.0f;  // last true vertical velocity [m/s] (mass-est accel diff)
  };

  void configure() {
    PidGains g;
    // Position/altitude: P on position, D-on-measurement = velocity damping.
    g.kp = cfg_.pos.kp;
    g.ki = cfg_.pos.ki;
    g.kd = cfg_.pos.kd;
    g.kd_tau = 0.0f;
    pid_px_.setGains(g);
    pid_py_.setGains(g);
    pid_pz_.setGains(g);
    pid_px_.setLimits(-cfg_.pos.a_lim_h, cfg_.pos.a_lim_h);
    pid_py_.setLimits(-cfg_.pos.a_lim_h, cfg_.pos.a_lim_h);
    // Vertical limits are re-set every cycle to the thrust-feasible range
    // (see update()); initialize to the static accel clamps.
    pid_pz_.setLimits(-cfg_.pos.a_lim_v, cfg_.pos.a_lim_v);

    // Attitude (tilt axes): P + small I; output = rate setpoint, clamped.
    g.kp = cfg_.att.kp;
    g.ki = cfg_.att.ki;
    g.kd = 0.0f;
    g.kd_tau = 0.0f;
    pid_att_theta_.setGains(g);
    pid_att_phi_.setGains(g);
    pid_att_theta_.setLimits(-cfg_.rate_max, cfg_.rate_max);
    pid_att_phi_.setLimits(-cfg_.rate_max, cfg_.rate_max);

    // Body rates: P + filtered D-on-measurement; ki = 0 in v1 (no trim moment
    // needed at hover — tilt is neutrally stable, §2.3).
    g.kp = cfg_.rate.kp;
    g.ki = cfg_.rate.ki;
    g.kd = cfg_.rate.kd;
    g.kd_tau = cfg_.rate.kd_tau;
    pid_rate_p_.setGains(g);
    pid_rate_q_.setGains(g);

    // Yaw: P + I + D-on-measurement straight to dQ; clamp to the dQ authority
    // so the yaw integrator anti-windups when the rotors saturate.
    g.kp = cfg_.yaw.kp;
    g.ki = cfg_.yaw.ki;
    g.kd = cfg_.yaw.kd;
    g.kd_tau = 0.0f;
    pid_yaw_.setGains(g);
    pid_yaw_.setLimits(-cfg_.act.dq_max, cfg_.act.dq_max);
  }

  CtrlConfig cfg_;
  Allocator alloc_;
  Pid pid_px_, pid_py_, pid_pz_;    // position/altitude (x, y, z)
  Pid pid_att_theta_, pid_att_phi_; // attitude (theta = pitch, phi = roll)
  Pid pid_rate_p_, pid_rate_q_;     // body rates (p = roll, q = pitch)
  Pid pid_yaw_;                    // yaw (r) -> dQ
  float m_hat_ = 8.0f;             // kg, mass estimate (hook, §8.2.7)
  float thrust_ff_ = 0.0f;         // N, vertical thrust FF bias (§8.2.6)
  float az_filt_ = 0.0f;           // m/s^2, LPF'd true vertical accel (mass-est gate)
  Prev prev_;
  CtrlDiag diag_;
};

// -------------------------------------------------------------- update() ---
inline const AllocCmd& CascadeController::update(const CtrlState& st,
                                                 const eskf::Vec3& p_sp,
                                                 float yaw_sp, float dt) {
  using eskf::Vec3;
  const VehicleParams& V = cfg_.veh;
  const ActuatorLimits& A = cfg_.act;
  const float g = eskf::kGravity;

  // --- 1. mass hook: hover-throttle estimate (§8.2.7) ----------------------
  // Valid only near level, thrust unsaturated, and the vehicle is ACTUALLY
  // quasi-static (LPF'd true vertical accel ~ 0, true vertical rate ~ 0):
  // then T ~= m g / cd. Gating on the COMMANDED a_z instead would deadlock:
  // under steady mass error the position loop holds equilibrium at a nonzero
  // commanded accel (m_hat(g - a_z) = m g), so the gate would never open.
  const Vec3 eul = eskf::eulerFromQuat(st.q);
  const float tilt = sqrtf(eul.x * eul.x + eul.y * eul.y);
  const float azRaw = (st.v_ned.z - prev_.vz) / dt;  // true vertical accel
  prev_.vz = st.v_ned.z;
  const float aa = dt / (cfg_.mass_est_az_tau + dt);
  az_filt_ += (azRaw - az_filt_) * aa;
  diag_.mass_est_active = (tilt < cfg_.tilt_small) && !prev_.alloc.t_sat &&
                          !prev_.alloc.w_sat && fabsf(az_filt_) < 0.3f &&
                          fabsf(st.v_ned.z) < 0.2f;
  if (diag_.mass_est_active && prev_.alloc.t_ach > 1.0f) {
    const float cd = cosf(prev_.alloc.d_pitch) * cosf(prev_.alloc.d_roll);
    const float m_inst = prev_.alloc.t_ach / (g * (cd > 0.2f ? cd : 0.2f));
    const float a = dt / (cfg_.mass_est_tau + dt);
    m_hat_ += a * (m_inst - m_hat_);
  }
  diag_.m_hat = m_hat_;

  // --- 2. position / altitude loops -> desired acceleration -----------------
  diag_.a_cmd[0] = pid_px_.update(p_sp.x, st.p_ned.x, 1.0f, dt);
  diag_.a_cmd[1] = pid_py_.update(p_sp.y, st.p_ned.y, 1.0f, dt);

  // Vertical: thrust-feasible accel clamp from the previous cycle's commanded
  // gimbal angles (§8.2.5): T = m_hat (g - a_z) / cd must stay in [t_min,
  // t_max]; pinning the output at a rail stops conditional integration.
  {
    const float cd = cosf(prev_.alloc.d_pitch) * cosf(prev_.alloc.d_roll);
    const float cdm = cd > 0.2f ? cd : 0.2f;
    const float a_lo = g - A.t_max * cdm / m_hat_;  // max thrust -> min a_z
    const float a_hi = g - A.t_min * cdm / m_hat_;  // min thrust -> max a_z
    pid_pz_.setLimits(fmaxf(-cfg_.pos.a_lim_v, a_lo),
                      fminf(cfg_.pos.a_lim_v, a_hi));
  }
  diag_.a_cmd[2] = pid_pz_.update(p_sp.z, st.p_ned.z, 1.0f, dt);

  // --- 3. tilt setpoints from horizontal accel (§2.2) -----------------------
  // a_h = g tan(delta); +pitch (nose up) tilts thrust aft -> -x accel.
  diag_.tilt_cmd[0] =
      eskf::clampf(-atanf(diag_.a_cmd[0] / g), -A.d_max, A.d_max);
  diag_.tilt_cmd[1] =
      eskf::clampf(+atanf(diag_.a_cmd[1] / g), -A.d_max, A.d_max);

  // --- 4. attitude loops -> rate setpoints ----------------------------------
  // Pitch loop: theta_cmd (tilt_cmd[0]) vs measured pitch eul.y -> pitch-rate
  // setpoint rate_sp[0]; roll loop: phi_cmd (tilt_cmd[1]) vs measured roll
  // eul.x -> roll-rate setpoint rate_sp[1].  rate_sp = {pitch, roll}.
  diag_.rate_sp[0] = pid_att_theta_.update(diag_.tilt_cmd[0], eul.y, 1.0f, dt);
  diag_.rate_sp[1] = pid_att_phi_.update(diag_.tilt_cmd[1], eul.x, 1.0f, dt);
  pid_att_theta_.limitIntegral(cfg_.att.i_lim);
  pid_att_phi_.limitIntegral(cfg_.att.i_lim);

  // --- 5. rate loops -> moments (mass-hook gain scheduling, §4.3) ----------
  // J_hat = J_nom (m_hat/m_nom): scaling kp/kd keeps the closed-loop tilt
  // dynamics invariant to mass (control_config.h header).
  const float jr = m_hat_ / V.m_nom;
  PidGains rg;
  rg.kp = cfg_.rate.kp * jr;
  rg.ki = cfg_.rate.ki * jr;
  rg.kd = cfg_.rate.kd * jr;
  rg.kd_tau = cfg_.rate.kd_tau;
  pid_rate_p_.setGains(rg);
  pid_rate_q_.setGains(rg);
  // Roll-rate loop (p_cmd = rate_sp[1] vs w.x) -> m_x; pitch-rate loop
  // (q_cmd = rate_sp[0] vs w.y) -> m_y.  mom = {x, y, z = dQ}.
  diag_.mom[0] = pid_rate_p_.update(diag_.rate_sp[1], st.w_body.x, 1.0f, dt);
  diag_.mom[1] = pid_rate_q_.update(diag_.rate_sp[0], st.w_body.y, 1.0f, dt);

  // --- 6. yaw loop -> dQ (§8.1) ---------------------------------------------
  // Wrap the setpoint next to the measurement so the error lies in [-pi, pi].
  const float yaw_sp_w = eul.z + eskf::wrapPi(yaw_sp - eul.z);
  PidGains yg;
  yg.kp = cfg_.yaw.kp * jr;
  yg.ki = cfg_.yaw.ki * jr;
  yg.kd = cfg_.yaw.kd * jr;
  yg.kd_tau = 0.0f;
  pid_yaw_.setGains(yg);
  diag_.mom[2] = pid_yaw_.update(yaw_sp_w, eul.z, 1.0f, dt);

  // --- 7. allocation (§3.3) --------------------------------------------------
  // Vertical force demand: hover FF (m_hat g) + mass-normalized accel command
  // + dQ->dT / thrust-shortfall FF from the previous cycle's allocation
  // (§8.2.6): positive when achieved lift fell short of commanded (rotor
  // clamps), raising the demand toward what is actually achievable.
  const float cd_p = cosf(prev_.alloc.d_pitch) * cosf(prev_.alloc.d_roll);
  thrust_ff_ = cd_p * (prev_.alloc.t_cmd - prev_.alloc.t_ach);
  const float f_z_req = m_hat_ * (g - diag_.a_cmd[2]) + thrust_ff_;
  diag_.alloc = alloc_.update(diag_.mom[0], diag_.mom[1], diag_.mom[2],
                              f_z_req, m_hat_, dt);

  // --- 8. bookkeeping ---------------------------------------------------------
  prev_.alloc = diag_.alloc;
  return diag_.alloc;
}

}  // namespace ctrl