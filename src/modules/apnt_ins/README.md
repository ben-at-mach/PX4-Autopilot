# apnt_ins

ECEF INS error-state EKF (20 states plus 12 carrier ambiguity slots) aided by Iridium APNT range rate and pseudorange, optionally by GPS L1 C/A raw observables (tight coupling), and by baro height. It runs next to EKF2 in shadow mode: nothing consumes its output. The filter follows `dippy/apnt_soop/filters/ins_ekf.py` and the delayed update follows `ins_delay.py` (method "approx") and `dippy/docs/apnt-implementation-plan.md` section 9.2, option 2b.

## Inputs

| Topic | Use |
|---|---|
| `vehicle_imu` (instance matching `sensor_selection`) | strapdown at full rate from delta angle and delta velocity |
| `iridium_apnt_svi` | range rate (`pseudorange_rate`) and pseudorange; bursts with `sv_id` outside 1..66, `state` 1 or 2, or non-finite fields are dropped |
| `vehicle_air_data` | baro height at 1 Hz |
| `vehicle_attitude`, `vehicle_global_position`, `vehicle_local_position`, `estimator_sensor_bias` | initialization from EKF2 only (position, velocity, attitude, IMU bias). Needs a valid, non-dead-reckoning EKF2 solution; `apnt_ins reset` re-initializes |

Outputs: `apnt_ins_state` (10 Hz) and `apnt_ins_aid_source` (one per measurement, for NIS). Both are logged when present.

## Enable

Set `APNT_EN=1` and reboot. Needs `iridium_apnt` data (PR #1) to be aided; without it the filter only dead-reckons.

## Delayed measurements (approach 2.b)

No history is stored. For an Iridium measurement with delay `dt`:

1. Back-propagate the current nominal position and velocity over `dt` with the last IMU acceleration, and the clock bias with the drift.
2. Form the innovation `y = z - h(x_d)` there.
3. Map the measurement row to the current error state, `H' = H (I - F dt + (F dt)^2 / 2)`, with the current `F`.
4. Inflate the noise, `R' = R + sum_i H'_i^2 Q_ii dt`.
5. Apply the usual gated scalar Joseph update to the current state.

Delays below 1 ms are applied without compensation. Baro is applied at arrival.

### Delay estimate

`time_of_validity_us` is GPS time and has no known relation to the FMU clock, and PPS is not used. The module tracks the smallest observed (reception - validity), creeping up at 100 ppm so it follows clock drift, and takes delay = (latency - floor) + `APNT_DLY_MIN` + queue age. `APNT_DLY_MIN` (0.12 s) is the median-to-p5 latency measured on the Jetson serial path; it is not measured on the CANnode path. Measurements with delay above `APNT_DLY_MAX` are dropped.

## Initialization

The filter starts from three groups of values, each with its own source.

| What | Source | Select with |
|---|---|---|
| Position (and velocity) | EKF2 (default); Iridium `iridium_apnt_position` + `iridium_apnt_velocity`; command line | `APNT_INIT_POS` 0 / 1; `apnt_ins init -l -o -a [-n -e -d]` |
| Attitude, gyro bias | EKF2 (default); accelerometer level + calibrated magnetometer heading; accelerometer level + command line heading | `APNT_INIT_HDG` 0 / 1; `apnt_ins init -y` |
| Baro bias, local origin | baro height; the local origin follows EKF2 when it has one, else it is the initial position | none |

`apnt_ins init -l 47.397 -o 8.545 -a 488.0 -y 90` re-initializes once with a surveyed position (ellipsoid height) and a true
heading, velocity zero unless `-n -e -d` are given. Options not given use the parameter sources. `apnt_ins reset` re-initializes
from the parameter sources.

Without EKF2 attitude the vehicle must be at rest for `APNT_INIT_T` seconds (gyro mean under 0.1 rad/s, gyro and accel noise
under 0.05 rad/s and 0.5 m/s^2, accel norm within 1 m/s^2 of g). Roll and pitch come from the mean specific force, the gyro
bias from the mean gyro minus earth rate, the accel bias starts at zero. Magnetic heading is tilt-compensated and corrected with
the world magnetic model declination. It is rejected if the field strength differs from the model by more than 40 %.

Iridium position needs a fix with `pfom` at most `APNT_INIT_PFOM`, younger than 5 s. The initial position sigma is the larger of 20 m
and the reported covariance. The fix is advanced by velocity over its age. Velocity comes from a usable `iridium_apnt_velocity`,
else from EKF2 if valid, else zero if the alignment window shows the vehicle at rest. With no source the module waits and logs the
reason (also in `apnt_ins status`). `init_position_source` and `init_attitude_source` in `apnt_ins_state` record what was used.

Heading and the Iridium position are the weak points for an airborne start: a magnetometer or command line heading needs a stationary
vehicle, so for an in-flight start keep the EKF2 attitude.

## Outputs

`apnt_ins_state` and `apnt_ins_aid_source` describe the filter. The output predictor is a second copy of the state that
runs on the same IMU increments (same strapdown code) and tracks the filter state with first-order loops and rate limits
(`APNT_OUT_*`). It has no steps at Iridium updates and is published at the IMU rate (`APNT_OUT_RATE` 0) on:

| Topic | Type | Content |
|---|---|---|
| `apnt_ins_nav` | `ApntInsNav` | ECEF position, velocity, attitude; VCLL (geodetic position, NED velocity, attitude relative to NED at the vehicle); LTP (position, velocity, attitude relative to NED fixed at the origin); body rates; unapplied correction |
| `apnt_ins_odometry` | `vehicle_odometry` | Local position in the EKF2 map-projection frame, NED velocity, attitude relative to NED at the vehicle |
| `apnt_ins_local_position` | `vehicle_local_position` | Same origin as EKF2 (taken from it at init) |
| `apnt_ins_global_position` | `vehicle_global_position` | Latitude, longitude, ellipsoid and MSL height |
| `apnt_ins_attitude` | `vehicle_attitude` | Attitude relative to NED at the vehicle |

VCLL is the vehicle-carried local-level frame (NED axes follow the vehicle). LTP is a fixed tangent plane at the origin.
They differ in attitude and velocity axes once the vehicle has moved. The `apnt_ins_odometry` / `local_position` /
`attitude` topics follow the PX4 convention (VCLL attitude and velocity, local-origin position). The three `Alias` topics are
added to the `TOPICS` lines of the existing EKF2 message definitions. No controller reads them. See `CLOSED_LOOP_PLAN.md`.

Known gaps: reset deltas (`delta_xy`, `delta_heading`, ...) are not filled; the covariance used for the reported accuracy is
up to 100 ms old; the module still runs on `lp_default`.
## Numerics

Position, velocity, attitude, and clock bias are double (the H753 has a double FPU; not checked against the board build flags). Covariance is float. The clock bias is stored relative to the first pseudorange, whose ~1e14 m constant is kept in a separate double. The first pseudorange only sets that reference. 18x18 products are written as loops so the work-queue stack (`lp_default`) holds no matrix temporaries.

## GNSS tight coupling (`APNT_GNSS_EN`)

Inputs are `sensor_gnss_obs_epoch` (RXM-RAWX) and `sensor_gnss_nav_bits` (RXM-SFRBX) from the `ubx_hpe` driver. The driver does not decode ephemerides, so `apnt_ins_gnss.hpp` decodes GPS LNAV subframes 1 to 3 itself (IODE/IODC consistency, week resolved against the epoch week) and computes satellite position, velocity and clock from the broadcast ephemeris.

- `APNT_GNSS_EN`: 0 off, 1 pseudorange + Doppler, 2 also carrier phase (ambiguity states), 3 also delta phase (carrier change between epochs as a range rate, no ambiguity, replaces 2 since both use the same carrier). Runs together with Iridium.
- Extra states: GNSS clock bias and drift (separate from the Iridium clock) and one ambiguity per tracked signal (12 slots). A new ambiguity is initialized with its cross-covariance to the other states so its first epoch carries no information.
- Doppler is fused as range rate, code as pseudorange (satellite clock, relativity, TGD, Saastamoinen troposphere, Sagnac applied), carrier as range plus ambiguity. Sigmas scale with elevation and C/N0.
- Receiver latency is `now - timestamp_sample + APNT_GNSS_DLY` through the same delayed-update path as Iridium.
- Delta phase (mode 3): the carrier change between two epochs of one satellite (at most 2 s apart) is fused as a mean range rate. The model uses the strapdown displacement over the interval (INS position at the previous epoch plus the position corrections injected since), so it constrains velocity and clock drift without ambiguity states. The measurement variance includes the velocity and clock-drift random walk over the interval. A slip flagged by the receiver skips the epoch; an unflagged one is rejected once and the next epoch differences against the new phase.
- Cycle slips: flagged by locktime decrease, loss-of-lock or receiver clock reset (slot released). An unflagged slip of more than a few cycles is rejected by the gate and the slot is re-initialized after 3 rejects. A 1 cycle slip (0.19 m) is not detected.

Limits: GPS L1 C/A only (other constellations and signals are ignored), no ionosphere model (the ambiguity absorbs the mean, code keeps the rest), `APNT_GNSS_DLY` is an estimate, the ephemeris store and ambiguity bookkeeping are in a heap object created at start.

Real-data check (`replay/apnt_ins_gnss_replay.cpp`, 2026-11-24 airborne X20P log, PPK truth, ephemerides from the RAWX/SFRBX of the log): decoded ephemerides match the DLR RINEX broadcast file to 0.0000 m. The IMU there is synthesized from NAV-PVT velocity, so velocity numbers are optimistic. With added IMU bias and noise over 1 hour, starting 15 m off: carrier mode 4.2 m horizontal / 2.8 m vertical median vs PPK, 0.05 m/s; delta phase (mode 3) 4.1 m / 3.4 m, 0.034 m/s; pseudorange + Doppler 4.6 m / 4.5 m, 0.27 m/s. Measurement NIS is far below 1 (sigma defaults are conservative, not tuned). Not run on hardware, SITL end to end or NuttX.

## Known limits

- Start state comes from EKF2; no ground alignment.
- Initial clock drift is the `APNT_D0` parameter (-7.75 m/s on the logged receiver), with 1 m/s sigma.
- Not run on hardware. Unit tests are in `apnt_ins_test.cpp`; `replay/apnt_ins_replay.cpp` replays dippy log data offline against the Python filter (see Validation).
- No IMU lever arm, coning or sculling correction beyond what `vehicle_imu` already applies.

## Validation

- `apnt_ins_test.cpp`: finite-difference check of the error-state transition against the nonlinear mechanization, clock-reference and gate behavior, convergence on a synthetic scenario with 1e14 m pseudorange offset, and the delayed update (at 0.7 s delay, 4 seeds, the forward approximation beats applying the measurement at arrival).
- Replay against `dippy/apnt_soop/filters/ins_delay.py` on the 2026-11-24 log, 30 min, 0.7 s delay, method approx: same accept and reject counts (range rate 4038/0, pseudorange 4035/2), position difference median 0.017 m and max 0.20 m, velocity difference max 0.0135 m/s. Over 4 min at 0.3 s: max 0.07 m and 0.003 m/s. The Python filter was given the pseudorange with a constant removed: with the absolute ~1e14 m clock bias its `cb += d dt` rounds at 0.0156 m per step and drifts by meters over minutes.

Follow-up work (shared carrier modes, base station and differential formulations, alternative solvers): see GNSS_PLAN.md.
