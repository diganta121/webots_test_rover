# Literals audit: new code on nav/realsense-explorer

Rule (CLAUDE.md, Development Rules 2): everything tunable lives in `config/robot.yaml`, and code reads it from cfg.
This audit covers the NEW files of the branch. Behaviour is unchanged: every moved key has the value the code used before.

## Moved to `config/robot.yaml`

| File | Literal(s) | New key (robot.yaml) | Value kept |
|---|---|---|---|
| tools/field_doctor.py | `timedatectl` timeout `5` | `doctor.timedatectl_timeout_s` | 5.0 |
| tools/field_doctor.py | `layout_inputs`: default `config/arena.yaml`, `flip_h` / `flip_v` defaults `False` | none: now read from `world.arena_file`, `world.flip_h`, `world.flip_v` (keys already present) | same values |
| tools/zone_eval.py | dig / dump acceptance `0.5` / `0.3` (`ACCEPT_DIG`, `ACCEPT_DUMP`; the names stay, `tools/sensor_tamper.py` imports them) | `zone_eval.accept_dig_m` / `accept_dump_m` | 0.5 / 0.3 |
| tools/zone_eval.py | marker check `0.01` m, `0.5` deg | `zone_eval.marker_tol_m` / `marker_tol_deg` | 0.01 / 0.5 |
| tools/zone_eval.py | learned-obstacle match slack `0.30` | `zone_eval.detect_slack_m` | 0.30 |
| tools/zone_eval.py | "standing still" test `0.02`, `0.05` (x dt) | `zone_eval.still_speed_frac` / `still_yaw_frac` | 0.02 / 0.05 |
| tools/zone_eval.py | pass limits: ellipse `0.9`, distance `5` %, heading `10` deg, path ratio `1.5` | `zone_eval.pass_ellipse_in_min`, `pass_dist_err_pct_max`, `pass_yaw_err_max_deg`, `pass_path_ratio_max` | 0.9 / 5 / 10 / 1.5 |
| tools/zone_eval.py | brain HTTP port `8765` | existing `dashboard.port` (read from the run's cfg) | 8765 |
| tools/zone_eval.py | HTTP timeouts `5`, `10`, `20`, `60`; waits `120`/`0.5`, `90`/`1.0`, `60`/`1.0`; retry sleep `0.3`; stop wait `10.0` | `zone_eval.api_check_s`, `api_poll_s`, `world_read_s`, `down_s`, `brain_wait_s`, `brain_step_s`, `rtab_wait_s`, `rtab_step_s`, `nodes_wait_s`, `nodes_step_s`, `retry_s`, `stop_tree_s` | same values |
| tools/zone_eval.py | command-line defaults: `--sim-limit 1800`, `--wall 3600`, `--poll 0.3`, `--cycles 3`, `--stop-after 2`, `--distro cac-jazzy` | `zone_eval.sim_limit_s`, `wall_s`, `poll_s`, `cycles`, `stop_after`, `distro` | same values (still overridable on the command line) |
| tools/odom_drift.py | run length and pattern defaults: seeds 3, metres 10, leg 2.5, speed 0.3, turn 0.6, dt 0.05; simulated time limit `600.0` | `odom_drift.seeds`, `metres`, `leg_m`, `speed_mps`, `turn_rate_rad_s`, `dt_s`, `t_end_s` | same values |
| tools/tag_backend_compare.py | tag size `0.2`, images per row `10`, distance and variant grid, camera 1280 x 720, focal `907.5`, render size `200`, noise seed `1` | `tag_compare.size_m`, `images_per_row`, `width`, `height`, `focal_px`, `render_px`, `noise_seed`, `distances_m`, `variants` | same values |

`zone_eval.py` loads its block once through `zone_cfg()`; `check_brain_world` and `detection_report` take an optional `zc` and fall back to that block, so the existing two-argument callers (`field_doctor`, the tests) still work.

## Left as they are (reason)

| File | Literal(s) | Reason |
|---|---|---|
| autonomy/ai/discovery.py | fallbacks `11434`, `0.8`, auto `True`, `OLLAMA_HOST_URL` env name, `/api/tags` path | The fallbacks only serve partial dicts: `tests/test_ai_discovery.py` passes `{"auto": False}` and similar. The real advisor always passes the full `ai:` block, and `robot.yaml` holds the same values. Making the keys mandatory means changing those tests (not done here). The env var name is an interface (Ollama's own naming), like `OLLAMA_HOST`. |
| autonomy/ai/discovery.py | `/etc/resolv.conf`, `/proc/net/route`, route hex parsing, `0.0.0.0` default route | Operating-system interface, not a tunable. |
| autonomy/sim/sensor_errors.py | stream id `7919`, mask `0xFFFFFFFF`, `0.5` in the half-angle of a quaternion, pixel range `0..255` | The stream id selects the random stream: a config value would not change behaviour, but it would make the seed contract configurable. Maths and unit constants otherwise. Every tunable (`sim_errors:`) is already in `robot.yaml`. |
| tools/field_doctor.py | `1e6` (bytes to MB), `os.getgroups`, `grp` | Unit conversion and platform API. |
| tools/zone_eval.py | scenario geometry: start corner `0.8`, dig `1.0, 3.2` offsets, excavation x `0.75` / `0.30` (headon), keep-out radii `1.0 / 1.2 / 0.9`, rock radii and heights, feature spacing `9.0 / 5.0`, `1.8` / `0.5` placement margins, telling noise `0.05` m and 3 deg, `sigma_m 0.1`, `sigma_yaw 0.05 / 0.08`, `tag18` size `0.18`, grid `-0.5` / `+1.0` / `+8.0` margins, `ex, ey` default `2.0` | These define the test case. Putting them in `robot.yaml` would let a config change silently change what a named case means. If the owner wants them tunable, the right place is a scenario file per case. |
| tools/zone_eval.py | 8-connected diagonal cost `1.4142`, `0.01` minimum length, `9.0` / `1e18` sentinels, `[:120]` / `[:160]` message truncation | Maths, sentinels and display limits. |
| tools/zone_eval.py | `features.lidar: False`, `yolo.enabled: False` for the rover side, `stage=1` in the synthetic tag run, `fallback_passes: []` | Scenario and test-mode choices, documented in the tool docstring. |
| tools/odom_drift.py | the 90 degree turn `math.pi / 2` between legs; stage list (1, 2, 3) and its labels | The shape of the drive pattern. Changing it changes what is measured, so it stays in code with the docstring. |
| tools/tag_backend_compare.py | synthetic tag id `0`, grey background `128`, quiet zone `px // 8`, DICT_APRILTAG_36h11, `stage=1`, `fallback_passes: []` | Synthetic-image construction; the id, family and single-pass mode are part of the experiment. |
| scripts/install_ubuntu.sh | package lists `ROS_PKGS` / `SYS_PKGS`, udev vendor and product ids and rule text, `KEYRING` / `SOURCES` / `UDEV_RULES` paths, Ubuntu 24.04 / `noble` check, `sed -n '2,20p'` | The script runs before Python and before the venv exists, so bash cannot read `robot.yaml` without a bootstrap. The lists are an installer manifest, changed by reviewing the script. The ROS URLs and the venv path are already environment-overridable and documented in its header. Follow-up: move the lists to a plain manifest file the script reads. The udev ids also appear in `doctor.udev_patterns` (drift risk, noted). |

## Test results (this session)

`python -m unittest tests.test_ai_discovery tests.test_sensor_errors tests.test_field_doctor tests.test_zone_eval_checks tests.test_linux_paths`:
78 tests, 4 failures, all in `tests.test_linux_paths` (`InstallerDryRunTests` x2, `ShellSyntaxTests` x2). Every other module passes.
The four fail because the test runs `bash` with a Windows path (`C:\Users\...\scripts\install_ubuntu.sh`); the `bash` on this machine reads it as a relative path and reports "No such file or directory". No script or test in that file was changed in this session.
`py_compile` passes for `tools/zone_eval.py`, `tools/field_doctor.py`, `tools/odom_drift.py`, `tools/tag_backend_compare.py`, `tools/sensor_tamper.py`; `--help` runs for `odom_drift.py` and `tag_backend_compare.py`.
