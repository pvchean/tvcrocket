// SPDX-License-Identifier: MIT
// ============================================================================
// nav_state.h — the ONLY interface a control system needs from the estimator.
//
// Get a fresh copy after each IMU sample (200 Hz) with readNavState() in
// landingrocket.ino. Frames: NED world (x North, y East, z DOWN, origin = first
// valid GPS fix); body x forward, y right, z down. SI units, radians.
//
// ALWAYS check the valid flags. A false flag means: do not close a loop on it.
// ============================================================================
#pragma once

#include <stdint.h>
#include "eskf_math.h"

struct NavState {
  uint32_t t_us = 0;        // micros() of the IMU sample this state belongs to
  eskf::Quat q{1, 0, 0, 0}; // attitude, body -> NED, Hamilton [w x y z]
  eskf::Vec3 euler{0, 0, 0};   // roll, pitch, yaw [rad] (display; prefer q)
  eskf::Vec3 p_ned{0, 0, 0};   // position [m]; altitude = -p_ned.z
  eskf::Vec3 v_ned{0, 0, 0};   // velocity [m/s]
  eskf::Vec3 w_body{0, 0, 0};  // body rates, bias removed [rad/s]
  eskf::Vec3 a_ned{0, 0, 0};   // acceleration, gravity removed [m/s^2]
  // 1-sigma uncertainty from the filter covariance.
  float sig_tilt = 0, sig_yaw = 0;      // rad
  float sig_pos_h = 0, sig_pos_v = 0;   // m
  float sig_vel = 0;                    // m/s, worst axis
  float gps_age = 1e9f;                 // s since the last ACCEPTED GPS fix
  // Validity.
  bool tilt_ok = false;     // roll, pitch, body rates
  bool yaw_ok = false;
  bool vel_ok = false;
  bool pos_ok = false;
};
