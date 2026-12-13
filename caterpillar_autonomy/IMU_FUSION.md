# IMU fusion (V8 FUSE): D435i + BNO055 / BNO085, no magnetometer

The rover can carry two IMUs: the RealSense D435i (BMI055 gyro + accel, no magnetometer, no orientation output of its own) and a
BNO055 on the sensor ESP32 (or a BNO085 on the Jetson I2C). `imu.source` picks what feeds the core:

| `imu.source` | what the core gets |
|---|---|
| `bno055` (default) | the BNO055 only (its own fused orientation, IMUPLUS: gyro + accel) |
| `bno085` | the BNO085 only |
| `realsense` | the D435i only (gyro + accel, Mahony complementary filter in `adapters/realsense.py`; tilt from the accelerometer) |
| `auto` | `realsense` while it streams, else `bno055` |
| **`fused`** (new) | the yaw rate of **both** fused, see below. Falls back to the one that still lives |

The D435i IMU is **not** assumed to be better than the BNO055. Measure it (self-test step **IMU comparison**, below) and choose.

## How `fused` works (`autonomy/imu_fusion.py`, class `YawFuser`)

Per IMU, in the robot frame (each sensor's own mount: `imu.mount_matrix` for the BNO, `rs_imu_mount()` for the D435i):

1. **Yaw rate** `w_i = (R_rs_i . gyro_i)_z - bias_i`.
2. **Bias** is learned only while the rover is still: both gyros read almost nothing (window mean < `still_rate_rad_s`, scatter < `still_std_rad_s`)
   **and** nothing has driven the rover for `still_settle_s` (the adapter tells the fuser: `note_command`; a manual RC counts as driving).
   Reason (measured in the simulator): a straight drive with a small wheel-gain mismatch curves at ~0.015 rad/s, which looks exactly like a
   gyro bias to both gyros. The first bias is a running mean, then a `bias_tau_s` exponential average. While moving slowly
   (`|w| < rel_bias_max_w`) the NOISIER gyro's bias is pulled very slowly toward the quieter one (`rel_bias_gain`); this cannot tell a bias from a scale
   error, hence the small gain and the speed limit.
3. **Noise** is measured while still (std of the rate in a short window, EW average) and starts from `noise_prior` (CALIBRATE).
   Weights are `1 / var_i` (inverse variance).
4. **Outliers.** An IMU is dropped (event "IMU fusion: ... dropped (why)") and the other carries the heading when it is: not finite,
   saturated (`sat_rad_s`), frozen (`flat_n` identical raw samples in a row while the other one turns), stale (`max_age_s`).
   It comes back by itself when its data is valid again (a frozen one when its value changes). Both gone = no IMU sample (the core
   falls back exactly as with no IMU). A disagreement beyond `outlier_floor_rad_s + outlier_sigma * sigma` is reported (rate limited);
   the quieter gyro simply weighs more (there is no third reference to say which one is wrong).
5. **Output.** An `ImuSample` in the PRIMARY IMU's sensor frame (`imu.fusion.primary`, so `imu.mount_matrix` stays valid) whose yaw is the
   integral of the fused rate and whose roll / pitch come from the base IMU's own attitude (RealSense: accelerometer tilt through the Mahony filter;
   so when the D435i is the only IMU it is also the tilt source). Base = primary while it lives, else the other one. Yaw is continuous across
   a switch. The tag re-zero (`ImuHeading.zero_world`) works on it as on any IMU.
6. No magnetometer anywhere: the BNO055 stays in IMUPLUS, the BNO085 uses the game rotation vector. Heading drift is bounded by the tags only.

Zero cost when `imu.source` is not `fused`. Hardware: `adapters/hardware.py` (`_fuser()`, `imu_source()`); simulator: `SimIO` with `sim.dual_imu.enabled`.

## Configuration (`config/robot.yaml`, `imu.fusion.*`)

All keys are commented there. The ones to set from measurements: `noise_prior` (the IMU comparison step proposes them), `primary`.
Mount of the D435i IMU: `imu.rs_mount_matrix` (3x3, sensor -> robot) or derived from `depth.pitch_deg / roll_deg / yaw_deg`.
Time stamps: samples of both IMUs must be on the host clock (the RealSense callback stamps with `time.monotonic()`); **untested on the rover**.

## Numbers (simulator only, nothing measured on a rover yet)

The simulated pair (`autonomy/sim/dual_imu.py`, plausible not measured): BNO055-like noise 0.004 rad/s per sample, residual bias 0.0005 rad/s
(1.7 deg/min), bias walk 5e-5, 0.05 s lag; D435i-like noise 0.010, bias 0.0012, walk 1.5e-4. Each integrates its own rate for its heading.
Script: 20 s still, then 5 s turn / 5 s drive / 5 s turn back / 5 s drive for 300 s with 8 s of standing every minute.
`tests/test_imu_fusion.py`, RMS heading error over the 300 s, mean of 3 seeds (`FUSE_VERBOSE=1` prints them):

| source | RMS heading error |
|---|---|
| bno055 alone | 7.9 deg (8.2 / 7.1 / 8.4 per seed) |
| realsense alone | 13.0 deg (16.6 / 10.6 / 11.7) |
| **fused** | **2.3 deg** (1.0 / 3.6 / 2.4) |

Honest reading: most of the gain is the extra still-bias learning the single sources do not get in the stack (a real BNO055 also calibrates its own
gyro offset; the 0.0005 rad/s residual models that), plus averaging two independent bias walks. If the real devices already hold < 1 deg/min the gain will be
much smaller; the IMU comparison step and a 5 min still run on the rover are the way to find out.

One IMU dying at 60 s of a 150 s run (final heading error / RMS): D435i silent 3.4 / 1.4 deg, BNO055 silent -5.9 / 2.4 deg, D435i saturated
-1.1 / 0.8 deg; BNO055 frozen: within 14 deg at the end (a frozen gyro is recognised after `flat_n` = 15 samples, so up to ~0.3 s of its
share of a turn is lost: ~0.1 rad when it freezes at the start of a 0.5 rad/s turn).

## Choosing the source (procedure)

1. Self-test **IMU comparison** with `imu.source` bno055 (the D435i appears as the "other" IMU): 20 s still, then turn the rover by hand ~90 deg.
   It reports per IMU the noise (rad/s per sample), bias, the bias drift (slope of block means over the still phase), the scale of the D435i
   against the BNO over the turn, and `better_single` / `recommend` (`fused` when the two are within a factor ~5 in score, else the better one).
   The score is `noise * 100 + |bias|`: a heuristic, not a law. It proposes `imu.fusion.noise_prior.*` as fixes.
2. Run the **IMU heading drift** step for the source you pick (`imu.yaw_drift_deg_per_min`), and for `fused` after both are mounted and calibrated
   (gyro scale: `Gyro units`, mount: `IMU mounting orientation` for the BNO; the D435i mount from `depth.*`).
3. Set `imu.source: fused` only when both IMUs stream; otherwise the problems list says which one is missing and the other carries on.
   If the scale of the two differs by more than ~3 %, fix `imu.gyro_scale` / the mount first: fusing two gyros with different scale blurs the turn size.

## VIO (task 3): measured in the simulator

`tools/vio_kinsim_eval.py` runs the standard stage-4 tag missions on the kinematic simulator's terrain world (textured gray + depth, 160x96),
three variants: VIO off / measure only (`vio.enabled`) / on (`vio.use_for_odometry`). Flat terrain, seeds 1-3, 10 m of driving;
dead-reckoned end-point error against the truth: command model 1.5 / 8.5 / 5.5 m, IMU speed + yaw 0.35 / 0.60 / 0.56 m, encoders (wheel-slip blind) 9.4 / 4.0 / 5.5 m,
**VIO 0.086 / 0.111 / 0.089 m** (path length 1 % short). On the medium terrain (the mission faults in every variant; unrelated to VIO) 3-7 m driven:
IMU 0.06-0.14 m, VIO 0.03-0.05 m. Speed: 1.4-1.8 ms median, 2.7-3.1 ms p95 per frame (160x96; the 424x240 gate is in `tests/test_vio.py`).
The pose FILTER error, which tags and LiDAR keep correcting, did **not** improve with `use_for_odometry` (flat, mean error off 0.098 / 0.025 m, on 0.104 / 0.031 m, seeds 1 / 2;
final error depends on when the mission ended). Nothing blocked the VIO in the simulator, so nothing was changed in `autonomy/vio.py`.
Decision: `vio.use_for_odometry` stays **off**. It is a better dead-reckoner than the IMU, but at stage 4+ the filter does not gain from it here;
it may matter when tags are not visible for long (stage 1-3, a hidden-tag search) or on sand with slip the simulator does not model. This needs the rover (sand, sunlight, the real D435i IR image).

## Hardware default and health (v10, branch v10/hw)

* `profiles.hardware.imu.source` is `fused`: the D435i IMU and the BNO055 on the sensor ESP32 both drive the yaw rate. The webots and
  simulator profiles keep `bno055`. Set `source: bno055` (or `realsense`) to go back to one IMU.
* **No BNO055 board, no BNO055 reporting** (2026-12-11): a BNO055 is expected only while the custom LiDAR/IMU ESP32 or an IMU board on
  `hardware.imu_port` is connected (`HardwareIO.has_bno_board()`). With an RPLIDAR there is no `bno055` health line, no
  `bno055 not streaming` or `IMU fusion:` problem, and the BNO055 self-test steps are skipped; the RealSense IMU alone drives the heading
  (the routing is unchanged). If it stops: `IMU: the RealSense IMU is not streaming...` and the rover holds.
* Routing lives in `adapters/hardware.py: HardwareIO._route_imu(f)` (called by `read_frame`), so it can be tested without a device.
* Health, in the status dict (`health()["imu"]`): `driver` = the IMU that drives the heading right now (the fuser's base); `lines` = one
  line per IMU, `{bno055: {...}, realsense: {...}}`, each `alive`, `age_s` (since its last sample, None = never) and `why` (`stale`,
  `not finite`, `saturated`, `frozen`, `no samples yet`, or `silent for N s` outside fused mode). In fused mode the lines are the fuser's own
  view (`imu_fusion` in the frame aux has the bias, sigma and time of the last sample per IMU).
* Problems list: one line per silent IMU in fused mode (`IMU fused: bno055 not streaming (stale): the other IMU carries the heading`); when
  both are silent `IMU fused: no IMU is streaming (...): no heading, the rover holds until one streams again`. The fuser's own events
  (`IMU fusion: ... dropped`, `... is back`) are in the problems list as well.
* Both silent: no IMU sample (the 0.2 s hold runs out), the heartbeat `imu` goes stale and the watchdog holds the rover (`Watchdog`,
  critical). A silent IMU that comes back is used again by itself.
* Tests: `tests/test_imu_fused_health.py` (both alive, each one silent, both silent with the watchdog check, revival, never started,
  the health dict in fused and non-fused modes). Not verified on the rover: the timestamps of both IMUs on the host clock (IMU_FUSION.md
  "Time stamps"), the D435i mount (`depth.*`), the gyro units of the BNO055 on the rover.
