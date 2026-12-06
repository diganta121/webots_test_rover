# Claude Log

## 2026-12-06 — Dependency and documentation cleanup
- Added `matplotlib` to `caterpillar_autonomy/requirements.txt` and created a Python 3.13 venv with the project requirements.
- Reconciled the stack README and USAGE test-count text to the latest merged-branch result (319 tests), and removed the duplicate CALIBRATION.md entry from the README.
- Moved the Matplotlib/documentation work from TODO.md's In Progress state to Done.
- Surveyed the environment: Windows 11, 16 CPU cores, 15.8 GB RAM, 137.9 GB free disk, RTX 4050 with CUDA, sufficient for the simulator and optional AI tools.
- Validation: `py_compile` passed for `tools/plot_run.py` and `autonomy/dashboard.py`; `python -m unittest tests.test_runlog -v` passed all 3 tests, including PNG generation.

## 2026-12-03 (4) — Review and merge PR #1
- Reviewed PR #1 (415 files, +41.5k/-3.4k): no secrets (matches were rule text in docs), all Python compiles, large files are the friend's existing weights/images/data. Full test suite not re-run (earlier: 319 tests, 3 failures, 2 errors).
- Owner had agreed the merge with the friend. Merged with a merge commit (history kept): `e64b2c8`, 2026-12-03 16:28 UTC. Branch `merge-all-branches` left on the remote.
- Still open: `rules-2026` and `calib-lab` not in the repo; `user_overrides.yaml` and `data/*` still tracked; test triage.

## 2026-12-03 (3) — Verify branch coverage and open the PR
- Verified every remote branch (`main`, `ai-vlm`, `cac-autonomy-v3`, `cac-autonomy-v4`, `cac-aoto-v2`) has 0 commits missing from `merge-all-branches`; local `main` (81137d2) is also contained.
- Logged in with `gh auth login` (account KL-Mithunvel, WRITE on `diganta121/webots_test_rover`); there were no PRs before this.
- Opened PR #1 `merge-all-branches` -> `main`: https://github.com/diganta121/webots_test_rover/pull/1 (not draft, not merged; merging is left to the owner/friend).
- Still open: `rules-2026` and `calib-lab` are not in the repo; personal state (`user_overrides.yaml`, `data/*`) still tracked.

## 2026-12-03 (2) — Merge the friend's branches into one PR branch and document the project
- **Context:** `origin` is the friend's repo (`diganta121/webots_test_rover`); the project had 5 branches and no map. Owner asked to merge everything into `main` via PR and write full documentation.
- **Survey (read-only):** branches form a chain `main` → `cac-autonomy-v3` → `cac-autonomy-v4` → `ai-vlm` (each an ancestor of the next); `cac-aoto-v2` is a separate one-commit branch that v3+ rewrote (trial merge: ~17 conflicts, mostly modify/delete). `gh` is not installed, so PRs cannot be opened from the CLI.
- **Owner decisions:** archive v2's docs and skip its code; push to the friend's repo and open a PR.
- **Done on branch `merge-all-branches` (from `main`):**
  - `0d9bdbd` committed the earlier docs work (v1-era `CLAUDE.md`, TODO, README, log; untracked 197 `.pyc`).
  - `1b8462a` merged `origin/ai-vlm` (contains v3 and v4). One conflict, root `.gitignore`: kept both sides, anchored the template's `data/` rule to `/data/` so the tracked `caterpillar_autonomy/data/` is not shadowed.
  - `ddb8f45` merged `origin/cac-aoto-v2` with `-s ours` (history reachable, tree unchanged). Archived its two docs byte-for-byte in `docs/archive/`.
  - Docs: new `docs/BRANCHES.md` (branch map, merge record, what is missing) and `docs/README.md` (index of all docs); rewrote `.CLAUDE/CLAUDE.md` (v1-era content was obsolete — the `core/`, `hardware/`, `vision/`, `mechanisms/`, `dashboard/` packages and SmartElex support no longer exist after v3), root `README.md`, `TODO.md`, `CLAUDE_INDEX.md`. The friend's own docs in `caterpillar_autonomy/` were left in place (they cross-link) and are indexed, not rewritten. `CLAUDE.md` now points to the stack's own `caterpillar_autonomy/CLAUDE.md` instead of duplicating its invariants.
- **Key finding:** the friend's `CONTEXT.md` says branches **`rules-2026` and `calib-lab` exist only on their laptop** (2026 rules, calibration lab, fuzzing fixes, arena-edge protections). They are not in this repo, and the friend recommends running the rover from `calib-lab`. The merge is therefore not complete until those are pushed. Recorded in `docs/BRANCHES.md`, `CLAUDE.md` and `TODO.md`.
- **Tests (merged branch, Python 3.13.7, numpy 2.2.6, no pupil_apriltags / matplotlib):** 319 tests, 723 s, 3 failures + 2 errors. Two errors = `matplotlib` missing. `test_imu_mount_calibration_on_a_rotated_imu` is on the friend's known-flaky list. `test_vo_scale_flags_a_wrong_camera_height` and `test_stage1_reaches_standoff_from_several_starts` are not on that list and were not investigated. The tests did not modify the working tree.
- **Not done / left for the owner:** opening the PR (`gh` is not installed; the branch push result is in the next bullet); getting the two missing branches; tracking of `user_overrides.yaml` and `data/*` (personal state committed by the friend) not changed; `webots-sim1..4` and `components/` untouched per instruction.
- **Push:** `git push -u origin merge-all-branches` succeeded (new branch on the friend's repo; `main` there untouched). PR must be opened in the browser: https://github.com/diganta121/webots_test_rover/pull/new/merge-all-branches
- **Notes:** PowerShell 5.1 here adds a BOM with `Set-Content -Encoding utf8` and `-F -` heredocs fail; commit messages are written via `[IO.File]::WriteAllText` with no BOM.

## 2026-12-03 (1) — Adopt the Claude rules library and document the v1 project
- Cloned `KL-Mithunvel/claude` into a temp directory and copied its contents (minus `.git`) into the repo root; committed as 81137d2. Replaced the template's own TODO/log/branch-policy text with this project's.
- Read the then-current `main` (v1 marker follower), filled `.CLAUDE/CLAUDE.md`, rewrote `TODO.md`/`README.md`, untracked `__pycache__`. Owner decisions: keep `LICENSE`, untrack `__pycache__`, do not change duplicated files (`webots-sim1..4`, `components/`) — document only. `CLAUDE-COMMON.md` untouched (shared file). Superseded by entry (2) for the stack description.

## Earlier history (template repo, `KL-Mithunvel/claude`)
- 2026-09-28 — Moved the machine-vision material to a separate branch there and added generic rules (Documentation Discipline, Secrets, Preflight Gates, Standard Project Layout, `.gitignore`, `tools/compute_survey.py`). Merged PR #3 (the "ok KLM" opener). Recorded that `main` and `machine-vision` are never merged there. That branch policy applies to that repo only.
