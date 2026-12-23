"""Sensors that keep talking but lie. The watchdog finds a SILENT sensor; this finds a frozen, covered or impossible one (tools/sensor_tamper.py, 2026-12-23:
with the depth picture frozen or covered the rover drove 16 m blind and said nothing). It only ever takes motion away or drops a reading.

depth(): '' or (kind, text). kind 'hold' = stand still, the picture cannot be believed; 'ahead' = nothing is seen in front because something is closer
than the camera can measure: no driving forward, turning on the spot and driving back the known way stay possible (the safety supervisor decides)."""
import math

import numpy as np

DEFAULTS = dict(enabled=True, frozen_move_m=0.05, frozen_turn_deg=5.0, min_valid=0.02, band_min=0.05, near_m=1.0, blind_s=0.4, part_s=0.15, imu_frozen_s=0.5, enc_dead_deg=25.0)


class SensorGuard:
    def __init__(self, cfg):
        self.c = {**DEFAULTS, **(cfg.get("sensor_guard") or {})}
        self.dcfg = cfg["depth"]
        self.key, self.key_pose, self.key_n = None, None, 0
        self.ref = 0.0                  # best share of valid pixels in the lower centre of the picture (falls very slowly: getting darker is not normal)
        self.part_ref, self.part_t = np.zeros(6), None      # the same for six strips across the rover's own width: a rock can be too close in only a part of the picture
        self.near = math.inf            # nearest thing in the lower centre in the last good picture
        self.bad_t = None
        self.state = ("", "")
        self.imu_key, self.imu_s = None, 0.0
        self.enc_turn, self.enc_move, self.enc_dead = 0.0, 0.0, False

    # ------------------------------------------------------------------ depth picture
    def depth(self, img, pose, t):
        """img: depth picture (m, 0 or not finite = no value); pose: odometry pose; every NEW picture."""
        if not self.c["enabled"]:
            return ("", "")
        d = np.asarray(img)
        ok = np.isfinite(d) & (d > 0)
        h, w = d.shape
        s = d[::7, ::5]
        key = (d.shape, float(np.nansum(np.where(np.isfinite(s), s, 0.0), dtype=float)), s.tobytes())
        valid = float(ok.mean())
        if key == self.key and valid > 0.0:
            if self._moved(pose, self.key_pose):
                self.state = ("hold", "the depth picture is frozen: the rover moved and the picture did not change")
            return self.state
        self.key, self.key_pose = key, tuple(pose)
        band, bok = d[int(h * 0.45):, int(w * 0.25):int(w * 0.75)], ok[int(h * 0.45):, int(w * 0.25):int(w * 0.75)]
        frac = float(bok.mean())
        flat = valid > 0.5 and float(np.ptp(d[ok])) < 0.01                                    # floor AND everything else at one distance: impossible
        blind = valid < self.c["min_valid"] or (frac < self.c["band_min"] and self.ref > 4.0 * self.c["band_min"])
        if flat:
            self.state = ("hold", "the depth picture has no structure (one distance everywhere)")
        elif blind:
            self.bad_t = t if self.bad_t is None else self.bad_t
            if self.near < self.c["near_m"]:
                self.state = ("ahead", "the depth camera sees nothing in front: something is closer than it can measure")
            elif t - self.bad_t >= self.c["blind_s"]:
                self.state = ("hold", "the depth camera sees nothing: lens covered or dazzled?")
            else:
                self.state = ("ahead", "the depth camera sees nothing in front")
        else:
            self.bad_t, self.state = None, ("", "")
            self.ref = max(self.ref * 0.9995, frac)
            self.near = float(np.percentile(band[bok], 5)) if bok.any() else self.near
            if self._part_blind(ok[int(h * 0.45):, int(w * 0.3):int(w * 0.7)], t):
                self.state = ("ahead", "the depth camera is blind in a part of the way ahead: something is closer than it can measure")
        return self.state

    def _part_blind(self, mid, t):
        """Two neighbouring strips empty that normally show floor. 2026-12-23: turned towards rocks 0.4 m away (measurable from 0.6 m), the
        rover drove into them: the rest of the picture looked fine, so nothing stopped it."""
        frac = np.array([s.mean() for s in np.array_split(mid, 6, axis=1)])
        gone = (frac < self.c["band_min"]) & (self.part_ref > 5.0 * self.c["band_min"])
        self.part_ref = np.maximum(self.part_ref * 0.9995, frac)
        if not (gone[1:] & gone[:-1]).any():
            self.part_t = None
            return False
        self.part_t = t if self.part_t is None else self.part_t
        return t - self.part_t >= self.c["part_s"]

    def _moved(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1]) > self.c["frozen_move_m"] or abs(math.remainder(a[2] - b[2], 2 * math.pi)) > math.radians(self.c["frozen_turn_deg"])

    # ------------------------------------------------------------------ IMU
    def imu_frozen(self, sample, moving, dt):
        """True while the IMU repeats one reading although the rover drives. A real IMU never gives the same numbers twice."""
        if not self.c["enabled"] or sample is None:
            self.imu_key, self.imu_s = None, 0.0
            return False
        key = (tuple(sample.q), tuple(sample.gyro), None if sample.acc is None else tuple(sample.acc))
        if key != self.imu_key:
            self.imu_key, self.imu_s = key, 0.0
        elif moving:
            self.imu_s += dt
        return self.imu_s >= self.c["imu_frozen_s"]

    # ------------------------------------------------------------------ wheel encoders
    def encoders_dead(self, wheel_steps, dyaw_imu):
        """All four wheels count nothing while the IMU says the rover turned: the encoders are dead, not the wheels stuck. Until they count again."""
        if not self.c["enabled"] or wheel_steps is None:
            return self.enc_dead
        m = max(abs(x) for x in wheel_steps)
        if m > 1e-4:
            self.enc_turn = 0.0
            self.enc_move += m
            if self.enc_move > 0.5:
                self.enc_dead = False
        else:
            self.enc_move = 0.0 if not self.enc_dead else self.enc_move
            self.enc_turn += abs(dyaw_imu or 0.0) if abs(dyaw_imu or 0.0) > 2e-3 else 0.0            # (2e-3 rad per tick: not the noise of a parked IMU)
            if self.enc_turn > math.radians(self.c["enc_dead_deg"]):
                self.enc_dead, self.enc_move = True, 0.0
        return self.enc_dead
