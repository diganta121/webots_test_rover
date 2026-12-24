# Odometry audit (2026-12-24, read-only; code of `nav/realsense-explorer`)

Source: `autonomy/core.py` `AutonomyCore._odometry` (line ~700), `_wheelspin` (~668), `_lifted`, `autonomy/encoders.py` (`EncoderHealth`, raw count checks), `imu_motion.py`, `filters.py`.

## What feeds the pose prediction (`ds`, `dth`, `src`, `scale`)
`scale` multiplies the process noise: bigger = less trusted.

| Order | Condition | Distance `ds` | Source `src` | `scale` |
|---|---|---|---|---|
| 1 | encoders on, wheel angles valid, health not FAULT, no dead side | wheel odometry | `enc` | 1 / trust (>= 1) |
| 2 | encoders unusable, IMU motion valid | `motion.ds` from IMU | `imu` | 1.5 |
| 3 | nothing else | commanded speed x `cmd_model.v_gain` | `cmd` | 3.0 |
| override | fresh visual odometry within 0.35 s | camera speed replaces the span | `vo` | 1.0 |
| override | VIO result fresh (`vio.use_for_odometry`) | VIO speed | `vio` | VIO noise |
| override | rover not commanded and no wheel counts (carried) | 0 | `enc` | 1.0 (`_lifted`) |

Heading `dth`: IMU delta if fresh, else IMU rate, else camera gyro (only while pivoting, no encoders), else wheels / commands.
Wheel slip: `_wheelspin` (camera sees < 50 % of wheel speed for 0.6 s while driving straight) swaps in the camera distance and sets scale 3.0.

## What happens when an input dies
| Input | Detection | Result |
|---|---|---|
| all encoders (`counts_per_rev: null` today) | `_encoder_feed_event`, `enc_state()` "NOT USED" | falls to row 2 (IMU) |
| one side dead | `guard.encoder_side` | the other side + IMU yaw fill the dead side, ERROR event |
| encoders wrong sign / IMU opposite | `health.opposite` | mission FAULT, stop |
| IMU silent > 5 s | `_noimu_s` | heading from camera / commands, ERROR, zone mission will not start |
| camera / VO | `vo["ok"]`, age | VO override stops, falls back to the row above |
| everything | | `cmd` (scale 3.0), tag fixes are the only correction |

## Gaps found (candidates for Track B edits)
1. The source (`src`) can change every tick but only some changes are logged: there is no single "odometry source switched A -> B" event and no health-panel line. (Add: debounced event + `live_problems` line.)
2. Uncertainty after a fallback comes only from `scale` (1.5 / 3.0). REGR-C and `FINDINGS_FUZZ.md` show `cmd` odometry drifting 0.6-1.0 m while `pos_std` claimed 0.18 m (stage 1). Needs a drift-rate model per source in config (`odometry.drift_*`), floor on `pos_std` growth while on `cmd`.
3. `counts_per_rev` is `null`: the encoder path is NOT USED on the real rover until measured. Raw count checks (dead / wrong way) work without it, but the distance estimate does not. A proposal from a straight drive vs camera distance does not exist yet.
4. No pose jump detector: a tag fix far from the prediction is handled by the tag gate (`PoseCheck`, advisory only) but nothing makes the rover search when the pose is doubtful.
5. Wheel slip is detected only while driving straight and only with VO fresh; IMU-vs-wheel mismatch during turns on sand is not used to down-weight.

UNVERIFIED on real hardware: all of the above is behaviour in simulators and unit tests only.
