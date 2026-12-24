# landingrocket — starter flight stack

Self-contained Arduino sketch for a thrust-vectoring lander (Falcon 9-style:
coaxial contra-rotating propulsor on a 2-axis gimbal, yaw via differential
torque): **ESKF state estimation** (MPU-9250 + NEO-M8N) wired to an
**example hold/hover controller** that you replace with your own algorithm.

Open `landingrocket.ino` in the Arduino IDE (or build with arduino-cli) —
everything it needs lives in this folder.

## Hardware wiring (ESP32)

| Device | Bus | Pins | Notes |
|---|---|---|---|
| MPU-9250 (IMU) | I2C | SDA = GPIO21, SCL = GPIO22 | addr 0x68 (AD0 low); AK8963 mag appears at 0x0C via the MPU-9250 pass-through (bypass) mode |
| NEO-M8N (GPS) | UART1 | RX = GPIO16, TX = GPIO17 | starts at 9600 8N1 (factory default); the sketch changes it to 115200, UBX only, NAV-PVT at 5 Hz |

Mount the IMU with the chip X axis forward and the chip Z axis up. The chip Y
axis then points left. `toBody_()` negates Y and Z to get the body frame
(x forward, y right, z down). The driver aligns the magnetometer axes with the
accelerometer axes. For a different mounting, change `toBody_()` only.

## Estimator output (for the control system)

`readNavState()` in the sketch returns a `NavState` (see `nav_state.h`): attitude,
position, velocity, body rates, acceleration, timestamp, 1-sigma values and four
validity flags. It is updated at 200 Hz. This is the only interface that a control
system needs.

| Flag | True when (change the limits in `readNavState()`) |
|---|---|
| `tilt_ok` | IMU data is fresh, tilt sigma < 5 deg |
| `yaw_ok` | IMU data is fresh, yaw sigma < 15 deg |
| `vel_ok` | `tilt_ok`, GPS accepted in the last 2 s, sigma < 1 m/s |
| `pos_ok` | `vel_ok`, horizontal sigma < 5 m |

The control system must check the flags. The filter reports a GPS loss but does not
decide what the vehicle does. The example controller does **not** check the flags.

The flags use the filter's own uncertainty. They cannot show a fault that the
filter does not model, for example a wrong mounting or a bad `magcal`.

Position is relative to the first valid GPS fix. With GPS altitude only, the error is
some metres: this is not accurate enough to detect touchdown. Add a barometer or a
range sensor for a landing.

## Set these values first

1. `kFieldDeclDeg`: the magnetic declination at your location.
2. `kMagOffsetUt`: send `magcal`, turn the vehicle through all directions, send
   `magcal` again, and copy the printed values into the sketch. Do this with the
   IMU installed in the vehicle.

3. `kGpsLever`: the GPS antenna position from the IMU.
4. `kGpsDelay`: 0.12 s is the ArduPilot value for the M8. Keep it if you have no
   measurement.

Then do this check by hand, with no propulsion: nose up gives positive pitch,
right side down gives positive roll, and a clockwise turn (from above) increases
yaw. Yaw is 0 when the nose points to true north.

## Build & run

```
arduino-cli compile --fqbn esp32:esp32:esp32 landingrocket
arduino-cli upload  --fqbn esp32:esp32:esp32 -p <PORT> landingrocket
```

Startup: keep the vehicle stationary — the first valid GPS fix defines the
local NED origin, ~1 s of stationary accel and gyro data initializes the ESKF, then
it is ready. Serial console (115200 baud):

```
arm               start holding the current position + yaw (bumpless)
disarm            stop controlling
pos <x> <y> <z>   position setpoint [m, NED, origin-relative]
yaw <deg>         yaw setpoint [deg]
magcal            start / stop the magnetometer offset calibration
```

Telemetry prints at 5 Hz: attitude, position, velocity, effector commands
(T, gimbal angles, rotor speeds), mass estimate, fix status, and `dtmax`: the longest
IMU interval since the last line. It must stay near 5 ms on your board.

## Files

| File | Role |
|---|---|
| `landingrocket.ino` | Main sketch: sensor plumbing, 200 Hz estimation loop, control seam, telemetry |
| `example_control.h` | **The replaceable example controller** (see below) |
| `eskf_math.h`, `eskf_core.h` | 15-state ESKF (quaternion attitude, NED pos/vel, gyro/accel biases) |
| `nav_state.h` | **Estimator output structure for the control system** |
| `mpu9250_driver.h`, `ubx_m8n.h` | IMU + GPS drivers |
| `control_config.h`, `pid.h`, `control_allocator.h`, `cascade_controller.h` | Example controller internals: vehicle model + tuned gains, anti-windup PID, priority allocator, 3-loop cascade |
| `test/` | Host tests of the filter and of the full sketch with simulated sensors |

Some comments refer to `docs/` reports that are not part of this package.

## Test

```
test/run.sh
```

This needs only `g++`. It runs the filter with known truth, then runs the real
sketch against simulated sensor registers and GPS bytes. These are simulations:
the code has **not** been tested on hardware or in flight.

## Replacing the controller

`example_control.h` is the only file a different algorithm needs. The sketch
depends solely on its contract:

- **Input** — `landing::EstState`: `{q, p_ned, v_ned, w_body}` (attitude
  body→NED Hamilton scalar-first, position/velocity NED, bias-corrected body
  rates), filled every cycle from the ESKF.
- **Output** — `landing::EffectorCmd`: `{thrust [N], gimbal_pitch [rad],
  gimbal_roll [rad], rotor_w1 [rad/s], rotor_w2 [rad/s]}`.
- **Calls** — `begin()` once on arm (cold integrators); `update(est, p_sp,
  yaw_sp, dt)` at 200 Hz (`dt` is the measured interval, nominally 0.005).

Keep those three and drop in your own class; also wire `writeEffectors()` in
the sketch (currently a stub) to your ESC/servo output.

## Caveats

- Vehicle params and gains in `control_config.h` are simulation
  placeholders (report §10 open questions) — **system-ID before real
  flight**. The cascade passed Phase 0 in sim against the true state;
  ESKF-in-the-loop flight testing is the next validation step.
- `writeEffectors()` ships as a no-op stub: no ESC/servo code here by design.
- The magnetometer corrects yaw only. Motor current near the IMU disturbs it.
- There is no GPS-loss failsafe. Velocity error grows to about 1 m/s in 10 s
  without GPS (worst simulated run). An armed example controller continues.
- The example controller differentiates the position estimate. Each GPS
  correction moves that estimate by some centimetres in one 5 ms step, which
  saturates the acceleration command for one cycle. Use `v_ned` for damping.
- `pos` and `yaw` setpoints sent before `arm` are discarded: `arm` replaces them
  with the current position and yaw.
