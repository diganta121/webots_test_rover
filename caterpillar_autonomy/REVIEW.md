# Review of the plan and the implementation (2026-11-30)

A look back over v1-v5 + A11-A13: what is worth keeping, what is a weak idea, and what to do next. The todo list at the
end ticks off what is already done.

## Good ideas (keep)

| Idea | Why it is good |
|---|---|
| One core, three front ends (hardware / Webots / kinematic sim) | Every behaviour can be tested without the rover; adapters hold all the differences |
| Safety supervisor last before `io.apply`, core exception = stop | One place that can always zero the motors; nothing drives around it |
| Turn guards + motion budgets | Found from a real rover bug (180 / 450 deg turns); a sign mismatch now stops in 10 deg instead of spinning |
| Multi-rate threads + measurement time + `PoseHistory` | Late camera / YOLO results are moved to now instead of applied as current: the right way to handle latency |
| One camera model per core, focal length from a tag without a chessboard | Removed the hidden "fix the FOV through the tag size" error |
| Behaviour timeline written where the change happens + spec completeness test | The tab can not silently drift from the code |
| Tests never touch `user_overrides.yaml` / `data/` | Real settings stay safe |
| Calibrations measured in Webots / sim with known truth (`webots_calib_check`, `sim_calib_check`, `vision_accuracy`) | Calibration numbers are checked, not assumed |
| YOLO per model on its own thread, `submit` never waits | A slow network can not stall the control loop |
| Cut-off box handling (this round) | A person 1 m away read 2.9 m; now reads ~1 m or closer (the safe side) |

## Weak or risky ideas (change or drop)

| Idea | Problem | Suggestion |
|---|---|---|
| Building more features before the basics are measured on the rover | A11-A13 (3 YOLO models, filter bank, PF, potential field) are all unverified on hardware while `camera.pitch_deg` (-10, a guess), `vision.tag_size_m` (0.2683, probably hiding an FOV error) and `turn_check` were never run there | **Freeze features**; do the rover calibration day first (todo P0) |
| Filter bank (shadow / fuse / chain) and the particle filter | All members get the SAME measurements, so fusing them adds little; the PF has no LiDAR scan-likelihood model, so it has no information the UKF lacks | Keep the UKF as default (it is). Keep the bank only as a diagnostic (shadow mode); either give the PF a scan-likelihood model (AMCL) or drop it |
| Pothole model (road photos) mapped straight to craters | On sand it found none of the rendered pits; on real sand expect misses AND false alarms (shadows, tracks), and a false crater blocks the planner | Make it advisory (label only) until fine-tuned on arena photos; collect a dataset (todo) |
| COCO model by default | AGPL-3.0, costs 14-100 ms CPU per image, and an arena rarely has people / chairs in it | Keep it off in competition runs; on in the lab for safety around people |
| `vision.pass_mode: all` on threads | The detector holds the GIL: 5 threads give 2.2x, not 5x; on these renders the extra passes found nothing the default missed | Leave `fallback` as default; if all-pass is needed, use a process pool (5 processes scale linearly) |
| Potential-field repulsive steering | Made the cluttered mission take 150-200 s instead of ~100 s | Keep the clearance cost in A*, keep steering off (it is) |
| `NO_PATH` set and then overwritten in the same cycle | An obstacle with no way around is never faulted: the rover can sit or dither | Fix it (todo P1); it changes behaviour, so test in the sim first |
| Timing- and chaos-sensitive tests (`test_rates`, SLAM crossing, IMU mount) | They fail on a busy laptop; flaky tests teach everyone to ignore red | Fix seeds, widen to statistical limits, or mark them `slow/flaky` and run them separately |
| `__pycache__`, `data/`, `.pt` weights tracked or untracked in git | Noise in every diff; the user's data got committed in 1eadb34 | `.gitignore` for `__pycache__/`, `*.pyc`, `models/*.pt`, `data/` |
| Hundreds of config knobs, live sliders | Easy to leave a wrong value; hard to know what is calibrated | A calibration report page and a Start gate on placeholders (B2) |

## More ways to improve it with software

1. **Pitch from the tags, online**: every tag sits at a known height; the tag's elevation in the image gives the camera pitch on every sighting. Average it (and show it): object distances then stay right even when the camera mount moves. Cheap and high value.
2. **Record and replay real runs** (B2 trace + replay): save frames + sensor lines + commands, re-run the core offline on them. The fastest way to debug what happened on the rover, and real test data for every later change.
3. **Pre-flight page / Start gate**: one screen with green / red for each calibration (pitch, tag size, focal, turn check, motor map, IMU), the camera fps and the link rates; refuse autonomous start on red unless overridden.
4. **Dataset collector for YOLO**: a dashboard button that saves frames (with the pose) when something is in view; fine-tune the rock / crater / pothole model on your own sand. This is what makes the vision models actually useful.
5. **Detection-rate vs range / angle table** for the tags on the real camera (B2): tells the search how far it can trust "not seen".
6. **Cut-off boxes, better**: also use the box top with a known object height when the width is cut too (the one remaining bad case), and slow down when a cut box is in the path.
7. **Search re-find**: the hidden-110 s tag case; use the coverage map to revisit the last-seen bearing after a full sweep.
8. **Process pool for tag passes** (only if all-pass is wanted).
9. **GPU torch** on the RTX 4050 (one command in `models/README.md`): YOLO 5-10x faster, frees the CPU for tags.
10. **Fast CI subset**: a GitHub Action running the quick tests (< 3 min) on every push; the 20-minute suite nightly.
11. ~~Dashboard auth~~: dropped by the owner (2026-11-30): no password on any dashboard; keep `dashboard.host` at 127.0.0.1 or a trusted network.

## Todo list

Done items are ticked.

### Done
- [x] Multi-rate pipeline, UKF, sand-safe search, 720 deg spin cap (v4)
- [x] Observability: narrative, ESP command chain, serial traffic, timing graphs (v5 A1-A4)
- [x] 30 fps vision budget, control loop 20-200 Hz selectable (A5)
- [x] Focal-length calibration without a chessboard, one camera model (A6)
- [x] Turn guards + motion budgets for every calibration (rover 180 / 450 deg bug)
- [x] Waypoints and routes in Setup
- [x] Code review + 8 fixes (turn_check on a stuck rover, mission retry timer, ...)
- [x] Behaviour tab: real states, search / align sub-diagrams, ordered transition timeline
- [x] YOLO: rocks + pothole + COCO models, per-model threads, labels, zone readout, pose-doubt check (A11)
- [x] Multi-pass AprilTag (`all | fallback`) (A11)
- [x] Potential-field map, filter bank + PF (A12, A13)
- [x] Vision accuracy tool on rendered images; pitch calibration from one photo
- [x] Cut-off YOLO boxes no longer read far too far
- [x] Docs: README, USAGE, CALIBRATION, CLAUDE, FLOW, PLAN_v5
- [x] Commit of v5.1 (8ff634e on cac-autonomy-v4; not pushed)
- [x] v6 (docs/archive/PLAN_v6.md): record + replay, run trace + path drawing (Runs tab, `tools/plot_run.py`), Jetson / Python 3.10 / platform settings, GPU torch measured, one pose-filter preset selector
- [x] PF decision: dropped from every choice (`tools/filter_eval.py`: never better, sometimes worse; numbers in docs/archive/PLAN_v6.md)
- [x] Webots tags: flat printed tags in `tools/make_world.py` (the AdvertisingBoard hid part of the tag off-axis; also the 0.24 m offset)

### P0: on the rover, before anything new
- [x] Push the branch (8ff634e is on GitHub in `origin/cac-autonomy-v4`)
- [ ] `Turn direction and size` (turn_check)
- [ ] Run `Camera focal length`. Done: printed tag measured, `vision.tag_size_m` 0.18 (owner, 2026-12-09)
- [ ] Measure `camera.pitch_deg` (`tools/vision_accuracy.py --photo pic.jpg --dist 2.5`)
- [ ] Check the camera delivers 1280x720 @ 30 fps (Connections tab), the Timing table at 50 Hz
- [ ] 10 approaches to a tag: record success rate and final error

### P1: software, small and high value
- [x] Fix `NO_PATH` (fault after `lidar.avoid_timeout_s`): competition mode recovers instead of a fault (50ff19c)
- [ ] Pitch from tag elevation, online average + display
- [ ] Pothole model advisory (label only) until fine-tuned
- [x] `.gitignore`: `__pycache__/`, `*.pyc`, `data/` (the two `models/*.pt` are kept in git on purpose, see `models/README.md`)
- [ ] De-flake / separate the timing and chaotic tests
- [ ] Wrong start pose is never corrected (0.8 m / 25 deg start error -> 0.4-1.3 m at the end, every filter): check the tag gate / re-init rule
- [ ] ArUco (OpenCV) fallback pass for small / oblique tags (pupil misses 9 views ArUco reads in Webots)
- [ ] Regenerate `worlds/lunar_arena.wbt` with flat tags (`python tools/make_world.py`), then re-run `tools/webots_calib_check.py` (its 1.76 m tape answer assumes the old 0.24 m board offset)
- [ ] Pre-flight page + Start gate on uncalibrated values

### P2: bigger
- [x] Record + replay of real runs (v6)
- [ ] YOLO dataset collector + fine-tune on arena photos
- [ ] Tag detection-rate vs range / angle table
- [ ] Re-find a tag hidden for a long time (coverage-guided revisit)
- [x] GPU torch (CUDA build installed, YOLO 6-12 ms on the RTX 4050)
- [ ] Process pool for tag passes if all-pass is wanted
- [x] PF dropped (v6)
- [ ] Fast CI subset on GitHub Actions (dashboard auth: dropped by the owner)
- [ ] Rest of B2: tag-follow blend, gyro yaw-rate loop, single ramp, PWM-to-speed tables, local/global map
