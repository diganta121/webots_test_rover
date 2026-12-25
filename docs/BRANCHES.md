# Branch history and merge record

Written 2026-12-03 while merging the friend's branches into `main`. Remote: `origin` = `github.com/diganta121/webots_test_rover`.

> **Now (2026-12-25): `main` = `nav/realsense-explorer` = `perf/terrain-step`.** By the owner's order `main` was moved forward to the work branch (fast-forward, no force). Everything below is history;
> where it says "`main` is behind" or "waiting for a pull request", that is over. Not in `main`: `nav/nav2-3d-terrain`, `origin/wip/mission-timing`, and on the Windows PC only `trial/floor-nav`, `wip/main-2026-12-09`,
> `rescue/2026-12-10-*`. `update-main-2026-12-24` (2 clean-up commits: old plans archived, scratch output untracked) was done on the work branch as well and is not needed.

## Why this file exists

The project was developed by one person across several long-lived branches with no written map of them. This file records what each branch was, how they relate, what was merged and how, and what is still outside the repository.

## Branches on `origin` at the time of the merge

| Branch | Tip | Relationship | What it holds | Outcome |
|---|---|---|---|---|
| `main` | `5917842` "fixed motor esp firmware" (2026-11-14) | base | The first working stack (v1: marker navigation, SmartElex/ESP32 backends, simple dashboard) plus the older `rover-waypoints-code/`, `webots-sim1..4`, `components/`, `simulations/`. | Base of the merge. |
| `cac-aoto-v2` | `508294d` "..." (2026-11-21) | **Separate** one-commit branch off `main` | A "v2" rewrite of the v1 stack (`core/interfaces.py`, `core/safety.py`, `estimation/`, `mapping/`, `mission/`, `planning/`, `adapters/`, tests, 2 big handover docs). | **Not merged as code.** v3 and later rewrote the same modules, so a real merge conflicts in ~17 files (mostly modify/delete). Recorded as merged with `-s ours` so its history is reachable. Its docs are kept in `docs/archive/`. |
| `cac-autonomy-v3` | `98a23b2` "e" (2026-11-26) | Ancestor of v4 and `ai-vlm` | The `autonomy/` package rewrite (one core, three front ends), logs, calibration, tests. | Merged (contained in `ai-vlm`). |
| `cac-autonomy-v4` | `8ff634e` v5.1 (2026-11-30) | Ancestor of `ai-vlm` | v4 (multi-rate pipeline, UKF, sand-safe search) and v5.1 (Behaviour tab, multi-model YOLO, filter bank, potential-field map). | Merged (contained in `ai-vlm`). |
| `ai-vlm` | `f8157fd` CONTEXT.md (2026-12-01) | Newest; **contains v3 and v4** | v6 (record/replay, Jetson, GPU YOLO), local VLM search guide, monocular depth, RealSense fixes, `CONTEXT.md`. | Merged into `main` via `merge-all-branches`. |

The branches form one chain: `main` → v3 → v4 → `ai-vlm`. `cac-aoto-v2` is the only side branch. That is why merging `ai-vlm` alone brings in v3 and v4.

## How the merge was done

On branch `merge-all-branches` (from `main`):

1. Committed the project-documentation work (`0d9bdbd`).
2. `git merge origin/ai-vlm` — one conflict, the root `.gitignore`. Kept both sides; anchored the template's `data/` rule to `/data/` so `caterpillar_autonomy/data/` (tracked app state) is not shadowed.
3. `git merge -s ours origin/cac-aoto-v2` — records v2 as merged without taking its tree.
4. Archived v2's two docs byte-for-byte in `docs/archive/`.
5. Rewrote the top-level docs against the merged code (this folder).

## NOT in the repository (important)

The friend's `caterpillar_autonomy/CONTEXT.md` (section 1) says two more branches exist **only on the friend's laptop** and were never pushed:

| Local-only branch | What it has (per CONTEXT.md) |
|---|---|
| `rules-2026` (= the friend's *local* `cac-autonomy-v4`, tip `8aad4fb`) | 2026 competition rules: tags only in the start zone, waypoints to excavation/dump zones, relocalise spot, two-tag heading, wall clearance, one-setting arena switch, per-arena memory. |
| `calib-lab` (tip `12d7f27`) | Everything in `rules-2026` plus the calibration lab (`tools/calib_lab.py`, `autonomy/extrinsics.py`), fuzzing and 16 bug fixes (`tools/fuzz_core.py`, `FINDINGS_FUZZ.md`), 2026 arena-edge protections (`autonomy/arena_edge.py`), RL assessment, RealSense fixes. |

The friend recommends running the rover from `calib-lab`, because the pushed `ai-vlm` lacks the 2026 rules, the acrylic-wall protection, the SLAM speed fix and the IMU-direction check. **Until those two branches are pushed and merged, this repository is missing that work.** `CONTEXT.md` expects conflicts in `autonomy/core.py`, `config/robot.yaml` and `CLAUDE.md` when `ai-vlm` and `calib-lab` are combined.

Action: ask the friend to `git push origin calib-lab rules-2026` (or send a bundle), then merge them on top of this branch. Tracked in `TODO.md`.

## Update 2026-12-06: where the code is now

- `rules-2026` (tip `8aad4fb`) and `calib-lab` (tip `43ce06b`) are **local branches in this clone**; both are ancestors of `v7-realsense-3d`.
  The table above ("NOT in the repository") is history: the work is here and on GitHub through `v7-realsense-3d`.
- `v7-realsense-3d` = `calib-lab` + V7 (RealSense 3D terrain, VIO; branches `v7/*`) + the v8 work of 2026-12-06 (`docs/archive/PLAN_v8.md`;
  workstream branches `v8/*` merged one at a time with merge commits naming each: hw, map, arm, lead, ai, fuse, gui, ros, auth, mapfix, cal).
  `main` (PR #1, #2) is older: it has `ai-vlm` but not `rules-2026` / `calib-lab` / v7 / v8.
- `git ls-remote --heads origin` on 2026-12-06 listed only `main`, `ai-vlm`, `cac-aoto-v2`, `cac-autonomy-v3`, `cac-autonomy-v4`, `klm-work`.
  **Pushed** later the same day: `origin/v7-realsense-3d` (tip 2f307a9 at push time) carries every `rules-2026` / `calib-lab` commit. Next: a PR to `main`
  after the open test regressions are settled (TODO.md -> REGR).

## Rules from the owner/friend that still apply

- New branches are cut from `cac-autonomy-v4` (friend's rule, `CONTEXT.md`). After this merge, the equivalent base is `main`.
- `caterpillar_autonomy/config/user_overrides.yaml` and `caterpillar_autonomy/data/*` are the friend's personal settings and pose memory ("never commit or reset them"), yet they are tracked on `ai-vlm`. See `TODO.md`.

## Inventory 2026-12-10 (integration onto the v9 line)

The line of work that continued after the 2026-12-03 merge is `v7-realsense-3d` -> `v9/int` (about 175 commits on top of the merged `main`). Today it was consolidated on
**`integration/2026-12-10`** (worktree `C:/Users/dutta/projects/webots_test_int`). `main` is **not** touched: it moves by a pull request from this branch, never by a direct push.

What `integration/2026-12-10` contains: `v9/int` + `v9/viz` (the 2026-12-07 wave: ROS bridge, GUI split, rover preflight, fault injection, calibration cross-check), the owner's
`origin/klm-work` (ROS 2 wrapper, operator GUI, Gazebo arena; see `caterpillar_autonomy/ROS_ROUTES.md`), `v10/port` (depth floor fit, first-360 scan, reverse guard, pattern
preflight) and the cleanup commits (personal state untracked, duplicate-key test). 37 local branches are ancestors of it (every `v7/*`, `v8/*`, `v9/*`, `ai-vlm`, `calib-lab`,
`rules-2026`, `cac-*`): they are history now and can be deleted by the owner whenever wanted. **Nothing was deleted today.**

| Branch / worktree | State | Note |
|---|---|---|
| `integration/2026-12-10` | the base from now on | worktree `webots_test_int` |
| `main`, `origin/main` | 1 commit (docs) not in integration, 126+ behind | update by PR from integration |
| `wip/main-2026-12-09` (worktree `webots_test`) | NOT merged on purpose | today's work on the old base: its encoder part duplicates v7's `motor_esp32_v2` encoder support and is kept for reference only |
| `v10/gui`, `v10/hw` | agent branches in progress (Haiku agents) | merged into integration when reviewed |
| `v7/*`, `v8/*`, `v9/*` (about 40 worktrees under `C:/Users/dutta/projects/v7wt/`) | merged, idle | `git worktree remove` + `git branch -d` when you no longer need the folders (each is a full checkout) |
| `origin/klm-work` | merged | owner's branch, ROS 2 route A |
| `rules-2026`, `calib-lab`, `ai-vlm`, `cac-*` | ancestors of integration | the friend's branches the 2026-12-03 notes said were missing: they are present and merged |

Personal runtime state (`config/user_overrides.yaml`, `data/*`) is no longer tracked (`.gitignore` already listed it). If your checkout has local edits of those files, copy
them away before you merge integration into it. Start a new machine from `config/user_overrides.example.yaml`.

### Worktree cleanup 2026-12-10 (owner: "clean up the many workspaces")
50 worktrees were reduced to 2: `webots_test` (the original folder, currently on `wip/main-2026-12-09`) and `webots_test_int` (`integration/2026-12-10`, the branch to work on).
48 folders were removed with `git worktree remove` (46 were clean and merged; no branch was deleted, any of them can be checked out again with `git worktree add <folder> <branch>`).
Four had unsaved work from earlier sessions; it was committed to local branches before the folders were removed, nothing was lost:
`rescue/2026-12-10-planner` (arc planner `terrain/local.py` + `tests/test_arc_planner.py`, debug scripts), `rescue/2026-12-10-sim` (`adapters/webots_io.py` edits, `tools/terrain_eval.py`),
`rescue/2026-12-10-v9viz` (RViz STVL config, `tools/capture_window.py`, screenshots), `rescue/2026-12-10-vio` (scratch, waypoints). The old `webots_test_v4` folder's personal settings / map state were copied to
`C:/Users/dutta/projects/backups/webots_test_v4_state_2026-12-10`; your live ones to `backups/rover_state_2026-12-10`.

## Branch state 2026-12-24 (chore/repo-cleanup)

`main` (`20883de`) is an ancestor of `nav/realsense-explorer`: a merge is a fast-forward, `git merge-tree` reports no conflict. `integration/2026-12-10`, `origin/v7-realsense-3d`, `origin/v9/viz`, `origin/klm-work`, `origin/ai-vlm`, `origin/cac-*` are all ancestors of `nav/realsense-explorer` (history only).
Branches with work NOT in it (1 commit each): `nav/nav2-3d-terrain` (alternate nav route), `trial/floor-nav` (floor map in Nav2, local), `origin/wip/mission-timing` (time bank / lanes, simulator batch runner), `wip/main-2026-12-09`, `rescue/2026-12-10-{planner,sim,v9viz,vio}` (rescued uncommitted work). Do not delete these without the owner.
Cleanup of this date: scratch output (`caterpillar_autonomy/data_v7/`) and a settings backup untracked (`.gitignore`); finished plans `PLAN_v5..v9.md`, `PLAN_AI.md`, `docs/PLAN_2026-12-10.md` moved to `docs/archive/`. Nothing deleted.

## Branch state 2026-12-25 (after the night of the Nav2 default)

| Branch | Tip | State |
|---|---|---|
| `nav/realsense-explorer` | `c7bcdd8` (local; `git branch -vv` showed the origin copy 8 commits behind) | The working branch: Nav2 on the 3D floor map is the default start; `main` (`20883de`) is an ancestor, so a merge is a fast-forward (117 commits) |
| `perf/terrain-step` | `c7bcdd8` (worktree `webots_test_perf`) | Same tip as `nav/realsense-explorer`; nothing of its own. **Waiting for a pull request** together with it |
| `update-main-2026-12-24` | `4573cc4` (on origin, worktree `webots_test_cleanup`) | 111 commits ahead of `main`: the field-test work (saved 3D map, field doctor, Ubuntu installer, odometry watch) and the same clean-up as `chore/repo-cleanup` under other hashes. Not an ancestor of `nav/realsense-explorer`; whether it is contained in it as content was not checked. **Waiting for a pull request** |
| `main` | `20883de` | Not changed. Never pushed to directly: pull request only |
Unchanged from 2026-12-24: `nav/nav2-3d-terrain`, `trial/floor-nav`, `wip/main-2026-12-09`, `rescue/2026-12-10-*`, `origin/wip/mission-timing` hold work that is NOT in `nav/realsense-explorer`. Do not delete them without the owner.
Personal state (`config/user_overrides.yaml`, `data/*`) is untracked since 2026-12-10; only `data/.keep` is tracked. The Webots results of the night live in a separate copy (`webots_floor`) and are summarised in `caterpillar_autonomy/EXPLORER.md`.

## State on 2026-12-25

The sections above are the record of 2026-12-03. Since then: `v7-realsense-3d` (carrying `rules-2026` and `calib-lab`), `v9/viz`, `integration/2026-12-10` and the rescue branches were built, and work moved to **`nav/realsense-explorer`** (current, on GitHub, 117 commits ahead of `main`; it contains `chore/repo-cleanup` and `perf/terrain-step`). `main` has not moved since 2026-12-11. `update-main-2026-12-24`, `trial/floor-nav` and `nav/nav2-3d-terrain` are not contained in the current branch. The table and timeline are in the root `README.md` (section "Branches (2026-12-25)"). Still to do: a PR of the current branch into `main` after the regression list in `TODO.md` is closed.
