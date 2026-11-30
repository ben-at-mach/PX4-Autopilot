# GNSS aiding: follow-up plan

Status: plan. The current implementation (README, "GNSS tight coupling") is undifferenced GPS L1 C/A code, Doppler, and either
ambiguity carrier (mode 2) or delta phase (mode 3) in one error-state EKF. Nothing below is built. Items are proposals to
evaluate, not decisions. Every item should be judged on the real-log replay (`replay/apnt_ins_gnss_replay.cpp`) and the
synthetic tests first, then SITL, then hardware.

Baseline to beat (2026-11-24 airborne log, 1 h, 15 m initial offset, IMU bias and noise added, median vs PPK):

| Mode | Horizontal | Vertical | Velocity |
|---|---|---|---|
| 1 PR + Doppler | 4.6 m | 4.5 m | 0.27 m/s |
| 2 + ambiguity carrier | 4.2 m | 2.8 m | 0.048 m/s |
| 3 + delta phase | 4.1 m | 3.4 m | 0.034 m/s |

The remaining error is mostly unmodelled L1 ionosphere and code multipath, not the filter structure. Any item that does not
address that will not move these numbers much.

## 1. Combining modes 2 and 3

Question raised in review: are ambiguity carrier and delta phase really the same information?

- Delta phase is `phi_k - phi_{k-1}`. With a constant ambiguity (`q_amb` = 1e-8 m^2/s) the ambiguity update already constrains the
  same range change, so fusing both counts one measurement twice (noise of `phi_{k-1}` is in the ambiguity estimate).
- It could still help when the ambiguity is allowed to float (ionospheric drift, larger `q_amb`), or as a slip-robust velocity
  channel while an ambiguity is re-initializing.

Work:
1. Split `APNT_GNSS_EN` into code/Doppler on, `APNT_GNSS_CP` (off / ambiguity / delta phase / both).
2. For "both", inflate the delta-phase variance for the shared noise, or fuse delta phase only for satellites whose slot was
   just (re)initialized.
3. Compare on the real log: error and NIS for ambiguity-only, delta-only, both, and both with larger `q_amb`. Accept only if it
   improves error without driving NIS further from 1 in the wrong direction (current NIS is far below 1 everywhere).

## 2. Base station and differential formulations

Needs an input that does not exist yet.

Inputs to define:
- A base observation topic. Prefer a vendor-neutral message that mirrors `sensor_gnss_obs_epoch` (same arrays and flags) plus
  base position and ID, so the same `Epoch` struct feeds both. Sources: RTCM 3 MSM4/MSM7 over MAVLink `GPS_RTCM_DATA` or a
  serial/network link, decoded on board or by the driver, or a second u-blox on the ground station.
- Base position (known, survey-in or fixed) and a latency/age measure for the base epoch. Match rover and base epochs on GPS time.
- The `ubx_hpe` design note about vendor-neutral raw messages (DESIGN.md) is the right place to settle the message.

Formulations, in increasing effort:
1. **Single-difference code and Doppler against the base** (pseudorange correction): removes satellite clock, most of the
   ionosphere and troposphere, and ephemeris error for short baselines. Cheapest, and attacks the actual error source. Still
   needs the rover clock state. This alone may beat all numbers above on short baselines.
2. **Double-difference carrier phase** (rover minus base, reference satellite minus the rest): removes receiver clock bias,
   leaves one integer ambiguity per satellite pair, and makes the ambiguity genuinely integer. Drops the GNSS clock bias from
   this path. Needs a reference-satellite choice with switching (highest elevation, lock time), and the double-difference
   noise correlation (the reference satellite's noise is shared) handled in the update, either as a correlated block or by
   whitening.
3. **Integer ambiguity resolution**: float solution from the EKF, then LAMBDA (or a bootstrapped or partial-fixing variant) with a ratio
   test, then constrain the filter to the fixed values. Needs a trustworthy float covariance, which the filter does not have
   today (NIS far below 1 means covariance is too large, so fixing would be rare). Fix the noise model first.
4. **Delta phase as a double difference** is the same idea in time: a base-differenced time difference needs no integer and no
   clock, and is the natural low-risk step before 2 and 3.

Open questions: baseline length limit for each mode, base outage handling (fall back to undifferenced), and what the INS
should publish for a downstream RTK consumer.

## 3. Alternative formulations and solvers

Things to try only if a measured problem points to them.

| Alternative | Why | Cost / risk |
|---|---|---|
| Stochastic cloning (state at the previous epoch) for delta phase | Exact time-difference model with cross-covariance, instead of the strapdown-displacement approximation plus added velocity random walk variance | 3 to 6 more states, cloning logic with delay handling |
| Iterated EKF (IEKF) for pseudorange | Large initial offsets (15 m start) linearize poorly, mostly relevant at init and after resets | More compute per update, small gain once converged |
| Square-root or UD factored covariance | Float covariance with 32 states and 1e14 m clock references is numerically tight; helps if the filter loses positive definiteness on target | Rewrite of the covariance code, flash and CPU |
| Sequential update vs batch update | Current updates are scalar and sequential per satellite; batch with correlated R is needed for double differences | Matrix inverse of the measurement block (up to ~10x10) |
| Sliding-window factor graph / batch least squares | Handles delayed, out-of-order measurements, slips and re-linearization properly, good for post-processing and a reference solution | Too heavy for the H753 work queue as is; useful offline as truth for tuning |
| Dual-frequency (ionosphere-free) or L1/L2 and L1/L5 combinations | Largest single accuracy gain without a base | Needs the driver to expose L2/L5 observations (RAWX already carries them) and decoders for CNAV/LNAV on those signals |
| Multi-constellation (Galileo, BeiDou, GLONASS) | More satellites, better geometry, faster first fix | Ephemeris decoders per system (F/NAV or I/NAV, D1/D2, FDMA), ISB states per system |
| Klobuchar or SBAS ionosphere model from LNAV subframe 4 | Removes part of the L1 ionosphere without a base | Small gain (about 50%), needs page 18 decoding |
| Ambiguity-free carrier smoothing (Hatch filter) | A cheap code smoothing without ambiguity states | Weaker than the EKF form, but useful as a baseline |

## 4. Noise model and consistency

Prerequisite for 2.3 and a worthwhile fix on its own: NIS is 0.00 to 0.06 on real data, so the sigmas are far too large. Work:
- Fit code, Doppler, carrier sigma against elevation and C/N0 from the log residuals (replay `CSV`/`DBG` output).
- Add a code multipath term and an ionosphere residual term that scale with elevation.
- Re-run NEES on the synthetic tests. The goal is NIS and NEES/3 near 1 with the same or better error.
- Check `APNT_GNSS_DLY` against a measured receiver latency (PPS vs RAWX time stamp, or log analysis).

## 5. Validation plan

- Keep the unit tests in `apnt_ins_gnss_test.cpp` as the regression gate; add a case per new path (base outage, reference satellite
  switch, slip on the reference satellite, ambiguity fix and wrong fix).
- Replay with a base: record a second receiver for the same flight, or use a CORS station and convert to the base topic.
- Compare to PPK for position, to NAV-PVT for velocity, and report with a truth IMU and with the added IMU errors, as now.
- Add SITL and hardware-in-the-loop runs before any item reaches a flight branch. None of the current GNSS work has run on
  SITL end to end or on NuttX.
