"""Odometry watch: makes the odometry choice visible and honest (docs/ODOMETRY_AUDIT.md gaps 1-5). Pure logic, no I/O.

* source switches (enc / imu / cmd / vo / vio) are debounced and reported ONCE per switch, plus a health-panel line while a fallback is in use;
* honest uncertainty: a fallback source drifts by a fraction of the distance driven since the last tag fix. The filter only grows its error as a
  random walk (about 2 cm after 5 m), a real bias grows linearly (REGR-C: 0.6-1.0 m on commanded speeds while the filter claimed 0.18 m). The
  process-noise multiplier that makes the filter's growth match `odometry.drift_rel[src] * distance` is returned by `noise_mult`;
* wheel slip in turns: the wheel yaw against the IMU yaw (only while turning); a lasting mismatch down-weights the wheels;
* pose jump: the pose changed between two steps by more than a tag fix or SLAM match normally does;
* counts_per_rev PROPOSAL from a straight drive (counts against the camera / IMU distance). Never applied here.
All numbers: `odometry:` in config/robot.yaml.
"""
import math


class OdomWatch:
    def __init__(self, cfg):
        self.c = cfg.get("odometry") or {}
        self.q = float((cfg.get("ekf") or {}).get("q_ds_rel", 0.08))     # the filter's own distance noise per metre
        self.src = None                  # the source in use (after the debounce)
        self._cand, self._cand_s = None, 0.0
        self.switches = []               # (t, from, to), last 20
        self.dist_since_fix = 0.0        # metres driven since the last absolute fix
        self._fix_t = None
        self.slip_ratio = 0.0            # EMA of |wheel yaw - IMU yaw| / |IMU yaw| while turning
        self.slip = False
        self._last_pose = None
        self.jumps = []                  # (t, metres)
        self.cpr = CprProposer(cfg)

    # ---------------------------------------------------------------- source
    def source(self, t, dt, src):
        """Returns (from, to) when the debounced source changed, else None."""
        if src == self.src:
            self._cand, self._cand_s = None, 0.0
            return None
        if self.src is None:
            self.src = src
            return None
        if src != self._cand:
            self._cand, self._cand_s = src, 0.0
        self._cand_s += dt
        if self._cand_s < float(self.c.get("switch_debounce_s", 0.5)):
            return None
        old, self.src, self._cand, self._cand_s = self.src, src, None, 0.0
        self.switches = (self.switches + [(t, old, src)])[-20:]
        return old, src

    RANK = {"enc": 0, "vio": 0, "vo": 0, "imu": 1, "cmd": 2}

    def fallback_line(self, best="enc"):
        """Health-panel text while the pose comes from a worse source than this configuration has (`best`: enc / imu / cmd); None otherwise."""
        if self.src is None or self.RANK.get(self.src, 2) <= self.RANK.get(best, 0):
            return None
        rel = float((self.c.get("drift_rel") or {}).get(self.src, 0.0))
        return (f"odometry: {self.src} only ({'IMU speed' if self.src == 'imu' else 'commanded speed'}), no wheel / camera distance. "
                f"Drift about {rel * 100:.0f} % of the distance: {self.dist_since_fix:.1f} m since the last tag = about {rel * self.dist_since_fix:.2f} m error")

    # ---------------------------------------------------------------- honest noise
    def fix(self, t):
        """A tag fix (or any absolute position) arrived: the drift counter restarts."""
        self.dist_since_fix, self._fix_t = 0.0, t

    def noise_mult(self, src, ds, scale):
        """Process-noise multiplier for this step: at least `scale`, and enough that the filter's std grows like rel * distance."""
        d = abs(ds)
        self.dist_since_fix += d
        rel = float((self.c.get("drift_rel") or {}).get(src, 0.0))
        if rel <= 0.0 or d < 1e-6 or not self.c.get("honest_noise", True):
            return scale
        need = rel * math.sqrt(2.0 * max(self.dist_since_fix, d) / d) / max(self.q, 1e-6)
        return max(scale, min(need, float(self.c.get("max_noise_mult", 40.0))))

    # ---------------------------------------------------------------- wheels against the IMU while turning
    def slip_check(self, dt, wheel_dth, imu_dth, w_cmd):
        """True while the wheels should count less (they report a different turn than the IMU)."""
        if abs(w_cmd) < float(self.c.get("slip_min_w", 0.2)) or imu_dth is None or dt <= 0:
            self.slip_ratio *= max(0.0, 1.0 - dt / 2.0)
        else:
            r = min(abs(wheel_dth - imu_dth) / max(abs(imu_dth), 1e-4), 3.0)
            self.slip_ratio += min(dt / 1.0, 1.0) * (r - self.slip_ratio)
        self.slip = self.slip_ratio > float(self.c.get("slip_ratio", 0.5))
        return self.slip

    # ---------------------------------------------------------------- pose jump
    def pose_jump(self, t, pose):
        """Call once per step with the pose as it is at the START of the step (after last step's tag / SLAM updates). Returns the metres of a jump or 0."""
        last, self._last_pose = self._last_pose, (float(pose[0]), float(pose[1]))
        if last is None:
            return 0.0
        d = math.hypot(self._last_pose[0] - last[0], self._last_pose[1] - last[1])
        return d

    def note_jump(self, t, metres):
        self.jumps = (self.jumps + [(t, metres)])[-20:]

    def status(self):
        return dict(src=self.src, dist_since_fix=round(self.dist_since_fix, 2), slip=self.slip, slip_ratio=round(self.slip_ratio, 2),
                    switches=len(self.switches), jumps=len(self.jumps), cpr=self.cpr.status())


class CprProposer:
    """encoders.counts_per_rev from straight drives: counts of the wheels against the distance the camera (or IMU) measured. PROPOSAL ONLY: the
    operator applies it (self-test fix / config); nothing here writes a setting."""

    def __init__(self, cfg):
        self.c = cfg.get("odometry") or {}
        self.r = float(cfg["robot"]["wheel_radius_m"])
        self.counts = 0.0
        self.dist = 0.0
        self._prev = None
        self.value = None

    def update(self, raw, ref_ds, w_cmd, v_cmd):
        if raw is None:
            self._prev = None
            return
        now = [abs(int(x)) for x in raw]
        prev, self._prev = self._prev, now
        if prev is None or ref_ds is None:
            return
        straight = abs(w_cmd) < 0.1 and abs(v_cmd) > 0.05
        if not straight:
            return
        d = [a - b for a, b in zip(now, prev)]
        live = [x for x in d if x > 0]
        if len(live) < 2:
            return                                     # a dead wheel must not lower the average
        self.counts += sum(live) / len(live)
        self.dist += abs(ref_ds)
        if self.dist >= float(self.c.get("cpr_min_m", 2.0)) and self.counts > 0:
            self.value = round(self.counts / self.dist * 2.0 * math.pi * self.r, 1)

    def status(self):
        return dict(dist_m=round(self.dist, 2), proposed=self.value)
