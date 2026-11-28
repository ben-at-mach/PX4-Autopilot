# Closing the loop: apnt_ins outputs into the control loops

Status: plan. Nothing here has been flown or run in SITL yet. `apnt_ins` currently runs as a shadow estimator and publishes
a smooth output state (output predictor) on its own topics. No controller consumes them.

Numbers marked **target** are design goals to be confirmed by measurement. Numbers marked **measure** are unknown today.

## 1. What the controllers consume

| Consumer | Reads | Sensitivity |
|---|---|---|
| `mc_att_control`, `fw_att_control`, `vtol_att_control` | `vehicle_attitude` (quaternion, `quat_reset_counter`) | Attitude loop. Lag adds phase directly in the inner loop. Rate loops use the gyro, not the estimator. |
| `mc_pos_control` | `vehicle_local_position` (x, y, z, vx, vy, vz, ax, ay, az, heading, `delta_xy`, `delta_heading`, `xy_reset_counter`, validity, eph/epv/evh/evv, limits) | Velocity loop differentiates velocity (low-pass filtered, `MPC_VELD_LP`), so velocity steps and noise become acceleration and tilt commands. Position steps become velocity commands up to `MPC_XY_VEL_MAX`. |
| `fw_pos_control` (TECS, L1 / path following) | `vehicle_local_position`, `vehicle_global_position`, `vehicle_attitude`, airspeed | TECS needs smooth height and height rate. Lateral guidance needs ground velocity and track. A position step looks like a cross-track error and rolls the aircraft. |
| `navigator`, `commander`, failsafes | `vehicle_global_position`, `vehicle_local_position` validity, eph/epv, `dead_reckoning` | Waypoint acceptance and position-loss failsafes. Validity and accuracy must be honest. |
| `vehicle_odometry` consumers (MAVLink, companion) | `vehicle_odometry` | Frame and covariance semantics. |

In PX4 the consumers read `vehicle_*`. EKF2 instances publish `estimator_*` and `EKF2Selector` copies the selected instance to
`vehicle_*` and handles instance switches. The `apnt_ins_*` topics use the same message types so the swap is a topic rename.

## 2. Vehicle classes and what matters

**Multicopter.** Highest bandwidth. Attitude must be at IMU rate with about one sample of lag (**target**: output age at the
controller under 5 ms, no additional jitter beyond the IMU sample period). Position and velocity steps matter more than
accuracy: a 20 m jump at hover with `MPC_XY_VEL_MAX` of 12 m/s commands a fast lunge. Use a low position slew
(`APNT_OUT_SLW_P` about 1 to 2 m/s, `APNT_OUT_SLW_V` about 1 m/s^2) and expect slow correction (tens of seconds for tens of
meters). The default 10 m/s slew in the module is a fixed-wing-friendly value, not a multicopter value.

**Fixed wing.** Lower attitude bandwidth (a few Hz), so a few milliseconds of extra lag is tolerable, but heights and rates
drive TECS directly. Vertical channel without GNSS is baro aided, so output height rate must stay smooth (**target**: no
steps in `vz` above 0.3 m/s). Horizontal corrections can be applied faster (`APNT_OUT_SLW_P` 5 to 10 m/s) because the vehicle
moves at 15 to 30 m/s, but a step still shows up as cross-track error, so keep the slew limit. Wind: EKF2 estimates wind from
airspeed. `apnt_ins` has no wind states, so airspeed-based features that read the EKF wind estimate keep using EKF2 until wind
states are added.

**VTOL.** Both sets of loops plus the transition. The estimator must not change character between the two modes. Check that
transition (pitch through large angles, airspeed and body-rate changes, tilt of the accelerometer-based gravity reference)
does not push the filter outside its linearization: this is a strapdown filter with no accelerometer-leveling, so large
dynamics are less a problem than for EKF2 but need to be tested. Controllers differ by phase, so run the multicopter slew in
hover and the fixed-wing slew in cruise, or pick the conservative one.

## 3. Requirements on the output stream

1. **Rate and latency.** Publish at the IMU rate (`APNT_OUT_RATE` 0). Timestamp is `timestamp_sample` of the last IMU
   increment. **Measure** `timestamp - timestamp_sample` and the time from `vehicle_imu` publication to output publication on
   target hardware. Both are logged.
2. **Work queue.** The module runs on `lp_default`. A closed loop needs it on an INS-class work queue (as EKF2 does, `INS0`
   to `INS3`) so a low-priority task cannot delay it. Change this before any flight with the outputs consumed and **measure**
   with `perf` that the loop is under budget on `px4_fmu-v6x` at IMU rate (the filter step runs every sample; the covariance
   is updated at 10 Hz).
3. **Smoothness.** No step in position, velocity or attitude beyond the slew limits, including at Iridium updates and
   at re-initialization (see 4).
4. **Resets.** On re-initialization the output snaps. Controllers shift their setpoints by `delta_xy`, `delta_z`, `delta_vxy`,
   `delta_vz`, `delta_heading` and by `delta_quat` in `vehicle_attitude`, keyed to the reset counters. These deltas are not
   filled yet. **Required before closing the loop.**
5. **Honest validity and accuracy.** `xy_valid`, `eph`, `epv`, `dead_reckoning` must reflect Iridium aiding age and the
   unapplied correction. Failsafe thresholds (`COM_POS_FS_*`, `NAV_ACC_RAD`) are tuned for GNSS accuracy of meters. With
   Iridium (about 20 to 30 m) they have to be re-tuned or the vehicle will not arm or will fail over.
6. **Source switching.** Preferred path: publish `estimator_*` instances plus `estimator_status`, with `EKF2Selector`
   choosing the instance (it already handles the reset deltas and instance switches). The alternative, a direct mux in
   `apnt_ins` that writes `vehicle_*` when a parameter says so, is simpler but needs EKF2's own publication stopped and
   duplicates selector logic. Decide when phase 4 starts.

## 4. Phases

| Phase | What | Pass criteria |
|---|---|---|
| 0 (done) | Shadow filter, output predictor, ECEF / VCLL / LTP outputs, unit tests, replay against Python | 5 filter tests and 4 output and frame tests pass; replay matches the Python reference (position median 0.017 m over 30 min) |
| 1 | Log replay of real flights through the full module: EKF2 GNSS as reference. Add outputs to the replay tool. | Output vs EKF2 in GNSS-good periods: lag from cross-correlation under 1 IMU sample; max step per sample within slew; position error vs GNSS in the range of the filter results |
| 2 | SITL, no loop closure. Add an Iridium simulator publishing `iridium_apnt_svi` from sim truth with the dippy geometry, noise and the measured delay distribution. Models: `sihsim_quadx`, `sihsim_airplane`, `sihsim_standard_vtol` (and `sihsim_xvert`); Gazebo `gz_x500`, `gz_rc_cessna`, `gz_standard_vtol` for plant fidelity. | `apnt_ins_*` tracks truth; stability across all three classes; runtime and WQ load logged |
| 3 | SITL, loop closed, GNSS denied. Run EKF2 with `EKF2_GPS_CTRL=0` as the baseline (baro, mag, dead reckoning) next to the `apnt_ins` source. Fly: hover hold, step commands, position-hold under wind, waypoint mission, loiter (fixed wing), transition and back (VTOL). Inject: Iridium outage, delay increase to `APNT_DLY_MAX`, 50 m position correction, re-initialization, IMU switch. | Hold error and tracking within agreed bounds; no oscillation at any injected event; no failsafe from validity flapping; compare against the GNSS-fed EKF2 run on the same model |
| 4 | Bench and HIL on `px4_fmu-v6x` with recorded Iridium and IMU data. Verify timing. Wire the selector path (3.6). | Loop time and CPU margin measured; outputs identical to SITL on the same data |
| 5 | Tethered / low-risk flight: multicopter first, with EKF2 GNSS as the controlling source and `apnt_ins` outputs logged; then switch the source on the ground (props off), then in a safe volume with a manual switch back to EKF2. Then fixed wing, then VTOL. | Each step repeats the phase 3 events on hardware with a pilot ready to switch back |

Fixed order of closure: multicopter, then fixed wing, then VTOL. Do not close the loop on a vehicle class before it passes
phase 3 in SITL.

## 5. What to measure on each model

- Estimate-to-truth error (position, velocity, attitude) and `eph` consistency (NEES).
- Output lag against the filter state and against truth, from cross-correlation on a swept maneuver.
- Largest per-sample step and largest jerk in each output, with and without injected corrections.
- Controller activity: attitude and thrust setpoint noise, TECS height-rate error, tracking error, with `apnt_ins` outputs against GNSS-fed EKF2.
- Compute: filter step time (max, mean) and CPU load at IMU rate.
- Behavior at the edges: Iridium loss, delay near the limit, re-initialization, IMU switch, arming with no Iridium fix.

## 6. Tuning plan for the output predictor

Start from the module defaults and re-tune per class by flying the corrections test (inject 30 m, 5 m/s, 5 degrees):

| Parameter | Multicopter | Fixed wing | VTOL |
|---|---|---|---|
| `APNT_OUT_TAU_P`, `TAU_V` | 0.25 s | 0.25 s | 0.25 s |
| `APNT_OUT_TAU_A` | 0.5 s | 0.5 s | 0.5 s |
| `APNT_OUT_SLW_P` | 1 to 2 m/s | 5 to 10 m/s | 2 m/s hover, 5 m/s cruise (**to decide**) |
| `APNT_OUT_SLW_V` | 1 m/s^2 | 3 m/s^2 | 1 m/s^2 |
| `APNT_OUT_SLW_A` | 0.05 rad/s | 0.1 rad/s | 0.05 rad/s |

These are starting points, not tested values.

## 7. Open items

- Initialization comes first: exercise every source (EKF2, Iridium position and velocity, command line, magnetometer heading) in SITL and on the bench before any loop closure. Check the stationary-alignment limits against real vibration on each airframe and the magnetometer check near motors and wiring. Initialization at rest is covered; an in-flight start still needs EKF2 attitude.
- Fill reset deltas (4) and decide the source-switching path (3.6).
- Move the work item to an INS work queue and measure (3.2).
- Iridium simulator for SITL (phase 2). It needs the satellite geometry from the dippy tools.
- Failsafe and arming thresholds for Iridium-grade accuracy (3.5).
- Wind estimation and airspeed fusion for the fixed-wing and VTOL cases.
- Time mapping from GPS time to FMU time: the module uses a running-minimum latency floor, not PPS. Quantify the error on the CANnode path and on the FMU-UART path before relying on the delay estimate in flight.
