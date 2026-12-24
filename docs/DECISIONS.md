# Decisions (newest first)

Format: date - question - votes (seat: option, confidence) - result - undo - look again. How: `docs/agents/COUNCIL.md`.

## 2026-12-25 - open, for the owner
- **Walls.** The rules forbid using them; `ekf.wall_fix` and `arena_edge.virtual_walls` do. Every Webots pass up to today had wall fixes available. No vote taken:
  a competition rule is not up for a vote. Next step: runs with clear walls and both switches off.

## Taken by the owner
- 2026-12-25: Nav2 (Smac 2D + Regulated Pure Pursuit) on the 3D floor map is the default; 1-3 simulators at a time instead of one.
- 2026-12-14: no LiDAR in the explorer setup; lost = spin and look for a marker; failed targets are queued again, never given up; no blind reverse.
