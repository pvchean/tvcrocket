// SPDX-License-Identifier: MIT
// ============================================================================
// pid.h — PID element for the tvdrone cascade controller. Shared by the
// Arduino sketch and the host simulation (same pattern as eskf_core).
//
// Features (per control-algorithms-report §8.1/§8.2):
//  - Conditional-integration anti-windup: the integrator accumulates only
//    while the output is unsaturated, or while the error would drive the
//    output back out of saturation.
//  - Hard output clamp [out_lo, out_hi].
//  - Optional first-order low-pass filtered D term on MEASUREMENT (never on
//    error, to avoid derivative kick on setpoint steps). D uses the negative
//    rate of change of the measurement.
//  - Optional setpoint-weighted P/I split (biquadral form): P acts on
//    (b*sp - mv), I on the full error. b = 0 -> plain PID on error.
// ============================================================================
#pragma once

namespace ctrl {

struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float kd_tau = 0.0f;  // D-term filter time constant [s]; 0 -> unfiltered
};

class Pid {
 public:
  void reset() {
    integ_ = 0.0f;
    d_filt_ = 0.0f;
    have_meas_ = false;
    saturated_ = false;
  }

  void setLimits(float lo, float hi) {
    lo_ = lo;
    hi_ = hi;
  }

  // One control step. sp/mv in the same units; output clamped to [lo_, hi_].
  // Returns the clamped output. `spt` is the setpoint used for the P/I split
  // (defaults to sp when b == 1 or when caller passes sp for both).
  float update(float sp, float mv, float b, float dt) {
    const float err = sp - mv;

    // --- D on measurement, first-order filtered -------------------------
    float d_term = 0.0f;
    if (g_.kd != 0.0f) {
      if (!have_meas_) {
        // First sample: seed the history, no derivative yet (avoids a kick
        // from the stale d_prev_ = 0 initial value).
        d_prev_ = mv;
        d_filt_ = 0.0f;
        have_meas_ = true;
      } else {
        // raw derivative of measurement (backward difference)
        const float d_raw = (mv - d_prev_) / dt;
        d_prev_ = mv;
        if (g_.kd_tau > 0.0f) {
          // low-pass: y += (x - y) * dt/(tau + dt)
          const float a = dt / (g_.kd_tau + dt);
          d_filt_ += (d_raw - d_filt_) * a;
        } else {
          d_filt_ = d_raw;
        }
        d_term = -g_.kd * d_filt_;  // stabilize against measurement rise
      }
    }

    // --- Unclamped output, for anti-windup decision ---------------------
    const float u_raw = g_.kp * (b * sp - mv) + integ_ + d_term;
    const float u_sat = u_raw < lo_ ? lo_ : (u_raw > hi_ ? hi_ : u_raw);
    saturated_ = (u_raw != u_sat);

    // --- Conditional-integration anti-windup -----------------------------
    // Integrate unless the output is pinned at a rail the error is pushing
    // further into (then integrating would only deepen the windup).
    const bool toward_sat = saturated_ &&
                            ((err > 0.0f && u_sat >= hi_) ||
                             (err < 0.0f && u_sat <= lo_));
    if (!toward_sat) integ_ += g_.ki * err * dt;

    return u_sat;
  }

  float integral() const { return integ_; }
  bool saturated() const { return saturated_; }

  // Integrator-authority clamp (cascade attitude loop, AttGains.i_lim): keeps
  // the I term within +-lim so P retains transient rate-setpoint authority.
  void limitIntegral(float lim) {
    if (integ_ > lim) integ_ = lim;
    else if (integ_ < -lim) integ_ = -lim;
  }

  void setGains(const PidGains& g) { g_ = g; }
  const PidGains& gains() const { return g_; }

 private:
  PidGains g_;
  float lo_ = -1e30f;
  float hi_ = 1e30f;
  float integ_ = 0.0f;
  float d_filt_ = 0.0f;
  float d_prev_ = 0.0f;
  bool have_meas_ = false;
  bool saturated_ = false;
};

}  // namespace ctrl