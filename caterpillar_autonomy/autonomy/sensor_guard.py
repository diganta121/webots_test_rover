"""Sensors that keep talking but lie. The watchdog finds a SILENT sensor; this finds a frozen, covered or impossible one (tools/sensor_tamper.py, 2026-12-23:
with the depth picture frozen or covered the rover drove 16 m blind and said nothing). It only ever takes motion away or drops a reading.

depth(): '' or (kind, text). kind 'hold' = stand still, the picture cannot be believed; 'ahead' = nothing is seen in front because something is closer
than the camera can measure: no driving forward, turning on the spot and driving back the known way stay possible (the safety supervisor decides).
picture(): distances that are all too long / too short, or mostly noise; encoder_scale(): wheels that suddenly count double.
A heading that creeps away is learned at stops by tag_heading.DriftLearner, never from the arena walls (competition rule)."""
import dataclasses
import math
from collections import deque

import numpy as np

DEFAULTS = dict(enabled=True, frozen_move_m=0.05, frozen_turn_deg=5.0, min_valid=0.02, band_min=0.05, near_m=1.0, blind_s=0.4, part_s=0.15, imu_frozen_s=0.5, enc_dead_deg=25.0, side_way_m=0.2,
                look_s=0.2, looks=3, noise_rel=0.04, floor_k=1.4, hill_m=0.35, doubt_way_m=2.0, doubt_v_mps=0.1, doubt_see_m=0.4, doubt_see=1.2, enc_jump=1.6, enc_max=4.5, enc_ref_min=0.2)
WRONG = "all distances of the depth camera are wrong"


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
        self.side_dead, self.side_s, self.side_yaw, self.side_n = "", [0.0, 0.0], 0.0, 0.0
        self.look_t, self.bad, self.good_n, self.wrong = -9.0, [], 0, ""      # last look at the distances; bad looks in a row (kind, factor); good ones; why the pictures are dropped
        self.floor_z, self.floor_n, self.floor_pitch, self.pitch_t = None, 0, None, 0.0       # height of the camera above the floor as this run has seen it; its last tilt
        self.doubt, self.doubt_t, self.doubt_way, self.doubt_ks, self.doubt_pose, self.doubt_drive = "", -9.0, 0.0, [], None, None     # the floor does not fit, but it may be a hill: drive slowly
        self.before, self.jump, self.jump_good, self.jump_pose = None, 1.0, 0, None                             # the look before this one; factor by which the whole picture jumped and did not jump back
        self.z_note = ""                                                      # the floor is not where depth.z_m says, and nothing tells which one is right
        self.enc_k, self.enc_sure = 1.0, True                                 # the wheels count this many times too much; confirmed by a turn against the IMU
        self.runs, self.pivots = deque(maxlen=200), deque(maxlen=20)          # normal ratios: (command, wheels / command) driving straight; wheels / IMU turning on the spot
        self.run, self.pivot, self.fast = None, None, []

    # ------------------------------------------------------------------ depth picture
    def picture(self, proc, fr, tag, t, pose=None, drive=None):
        """'' or why the distances of this picture cannot be used at all (then nobody may see it). Every new picture, before anything else uses it.
        The floor is the ruler: its height below the camera is known, and distances that are all k times too long put it k times too deep, at the same
        tilt. Recording of 2026-12-22 (2287 pictures): 0.88-1.12 x. proc: DepthProcessor; tag: tagdepth stats (tag range / depth); pose: odometry;
        drive: way so far on level ground by the camera with its depth, by the wheels (odomfuse Source.level_way).
        On top of a hill the floor ahead really is deeper (Webots 2026-12-25: 0.82 m instead of 0.60 = 1.4 x, the rover stood there for good). So a
        floor that does not fit is a doubt; it needs a witness, see _proven()."""
        c = self.c
        if not c["enabled"] or 0.0 <= t - self.look_t < c["look_s"]:
            return self.wrong or (self.bad[-1][0] if self.bad else "")
        self.look_t = t
        if self._noisy(fr.depth):
            why, k = "the depth picture is mostly noise, distances jump from pixel to pixel", 0.0
        else:
            self._see_jump(fr.depth, pose, t)
            known = self.floor_n >= 5                             # (before: floor_look asked a tag itself)
            why, k = self._floor_scale(proc, fr, tag, t)
            if why == WRONG and known:
                why, k = self._doubt(k, tag, pose, t, drive)
            elif why == "" or t - self.doubt_t > 3.0:
                self.doubt, self.doubt_way, self.doubt_ks, self.doubt_pose, self.doubt_drive = "", 0.0, [], None, None
        if why == "":                                             # the floor is where it belongs
            self.good_n, self.bad = self.good_n + 1, []
            if self.good_n >= c["looks"]:
                self.wrong = ""
            self.jump_good += 1
            far = pose is None or self.jump_pose is None or math.hypot(pose[0] - self.jump_pose[0], pose[1] - self.jump_pose[1]) > 1.5
            if self.jump_good >= 25 and far and not self.doubt:   # a rising ramp also makes too long distances look right for a while
                self.jump = 1.0
        elif why is not None:
            self.bad = [b for b in self.bad if b[0] == why and (k == 0.0 or abs(b[1] / k - 1.0) < 0.15)][-9:] + [(why, k)]
            self.good_n = 0
            if len(self.bad) >= c["looks"] and not self.doubt:
                f = float(np.median([b[1] for b in self.bad]))
                self.wrong = why + (f": they are {f:.1f} x the real ones (the floor looks that much too {'deep' if f > 1 else 'high'}). Restart the camera, check its depth unit" if k else "")
                self.state = ("hold", self.wrong)
        elif not self.wrong:                                      # no floor in view: no opinion
            self.bad = []
        return self.wrong or (self.bad[-1][0] if self.bad else "")

    def _see_jump(self, d, pose, t):
        """A wrong scale comes from one picture to the next and multiplies EVERY pixel by the same number. Driving over an edge does not: the ground
        in front of the wheels stays where it is. Also over a gap in the pictures when the rover did not move meanwhile."""
        j = max(1, d.shape[1] // 80)
        d = np.where(np.isfinite(d[::j, ::j]), d[::j, ::j], 0.0).astype(float)
        old, self.before = self.before, (d, pose, t)
        if old is None or old[0].shape != d.shape:
            return
        near = pose is not None and old[1] is not None and math.hypot(pose[0] - old[1][0], pose[1] - old[1][1]) < 0.05
        m = (d > 0) & (old[0] > 0)
        if not (near or t - old[2] <= 1.0) or m.mean() < 0.2:
            return
        q = d[m] / old[0][m]
        r = float(np.median(q))
        if (r > 1.3 or r < 1.0 / 1.3) and np.mean(np.abs(q / r - 1.0) < 0.12) > 0.7:
            self.jump, self.jump_good, self.jump_pose = self.jump * r, 0, pose
            if 1.0 / 1.2 < self.jump < 1.2:                       # it jumped back
                self.jump = 1.0
                self.wrong = "" if self.wrong.startswith(WRONG) else self.wrong

    def _see_drive(self, k, drive):
        """The camera's own motion is measured with its distances: k times too long = it sees the rover drive further than the wheels do. Only on LEVEL ground
        and only 'too long': down a crater wall the rover really slides (Webots medium 3, 2026-12-25: 1.5 x at 19 deg, while the floor also looked 1.5 x too
        deep), and slipping wheels look like distances that are too short. Level, in 12 Webots runs: 99 % of 411 stretches of 0.4 m below 1.1 x."""
        if drive is None:
            return False
        if self.doubt_drive is None or drive[1] < self.doubt_drive[1]:
            self.doubt_drive = drive
        cam, wheels = drive[0] - self.doubt_drive[0], drive[1] - self.doubt_drive[1]
        return k > 1.0 and wheels >= self.c["doubt_see_m"] and self.c["doubt_see"] < cam / wheels < 1.2 * k

    def _proven(self, k, r):
        """Is it the camera and not the ground? Witnesses: a tag seen just now (its own range against its depth), a jump of the whole picture, or the floor
        not coming back over doubt_way_m of driving (no hill is that long in front of the bumper: the camera looks 1-3 m ahead)."""
        if r is not None and abs(k * r - 1.0) < 0.2:
            return True
        return (self.jump != 1.0 and (self.jump > 1.0) == (k > 1.0)) or (self.doubt_way >= self.c["doubt_way_m"] and max(self.doubt_ks) < 1.6 * min(self.doubt_ks))

    def _doubt(self, k, tag, pose, t, drive=None):
        """The floor is k times too deep / too high -> as _floor_scale: (WRONG, k) = do not use the picture, ("", 1) = use it, slowly (self.doubt)."""
        r = tag.get("now") if tag and tag.get("now_n", 0) >= 3 else None
        if r is not None and abs(r - 1.0) < 0.15:                 # the tag says the distances are right: it is the ground
            self.jump, self.doubt, self.doubt_way, self.doubt_ks, self.doubt_pose, self.doubt_drive = 1.0, "", 0.0, [], None, None
            return "", 1.0
        if pose is not None:
            if self.doubt_pose is not None:
                self.doubt_way += math.hypot(pose[0] - self.doubt_pose[0], pose[1] - self.doubt_pose[1])
            self.doubt_pose = tuple(pose)
        self.doubt_ks, self.doubt_t = self.doubt_ks[-300:] + [k], t
        if self.wrong.startswith(WRONG) or self._see_drive(k, drive) or self._proven(k, r):
            self.doubt = ""
            return WRONG, k
        self.doubt = (f"the floor looks {k:.1f} x as far below the depth camera as it should: a hill or a hollow, or all its distances are wrong. "
                      "Driving slowly until a tag or the way ahead tells")
        if abs(k - 1.0) * self.floor_z > self.c["hill_m"]:        # more than any ground we drive on: as if it were wrong, but turning and backing out stay possible
            return WRONG, k
        return "", 1.0

    def _noisy(self, d):
        """Median bend between three neighbouring pixels of the floor area, relative to the distance. RealSense on the rover (2026-12-22): at most 0.7 %,
        simulator 1 %, 15 % noise: 23-28 %."""
        h, w = d.shape
        s = d[int(h * 0.55):: 1 if h < 200 else 3, int(w * 0.2):int(w * 0.8)].astype(float)
        m = np.isfinite(s) & (s > 0)
        m = m[:, :-2] & m[:, 1:-1] & m[:, 2:]
        return bool(m.sum() > 100 and np.median(np.abs(s[:, :-2] - 2 * s[:, 1:-1] + s[:, 2:])[m] / s[:, 1:-1][m]) > self.c["noise_rel"])

    def _floor_scale(self, proc, fr, tag, t):
        """('', 1) floor in its place | (text, factor) | (None, 1) cannot tell."""
        ff, j, d = proc.c.get("floor_fit") or {}, max(1, fr.depth.shape[1] // 160), fr.depth
        small = dataclasses.replace(fr, depth=d[::j, ::j], fx=fr.fx / j, fy=fr.fy / j, cx=fr.cx / j, cy=fr.cy / j)          # 1.5 ms instead of 5
        v0 = float(ff.get("v_min_frac", 0.55))
        fit = proc.fit_floor(small, v0, (0.25, 8.0), prior_pitch_deg=proc.c["pitch_deg"], max_angle_deg=float(ff.get("max_pitch_dev_deg", 15.0)))
        if fit is None:
            return None, 1.0
        sub = small.depth[int(small.depth.shape[0] * v0)::2, ::2]
        return self.floor_look(fit["z_m"], fit["pitch_deg"], fit["n"] / max(int((np.isfinite(sub) & (sub > 0.25) & (sub < 8.0)).sum()), 1), proc.c["z_m"], tag, t)

    def floor_look(self, z, pitch, share, z_cfg, tag, t):
        """One floor plane: camera height z over it, tilt (deg), share of the lower half of the picture on it. Returns as _floor_scale."""
        known = self.floor_n >= 5
        ref = self.floor_z if known else float(z_cfg)
        k, lim = z / ref, self.c["floor_k"]
        if 0.8 < k < 1.25 and share > 0.3:
            self.floor_n += 1
            self.floor_z = z if self.floor_z is None else self.floor_z + (z - self.floor_z) / min(self.floor_n, 20)
            self.floor_pitch, self.pitch_t = pitch, t
            return "", 1.0
        if not ((k > lim and share > 0.3) or (k < 1.0 / lim and share > 0.5)) or abs(z - ref) < 0.08:
            return None, 1.0
        # A wrong scale keeps the tilt of a moment ago (also on a slope); a slanted plane through the foot of a wall does not
        if known and abs(pitch - self.floor_pitch) > min(5.0 + 2.0 * (t - self.pitch_t), 10.0):
            return None, 1.0
        if not known:                                             # from the start on: a wrong depth.z_m looks the same (2026-12-22: 0.37 m set, 0.60 m real). A tag decides
            r = tag.get("ratio") if tag and tag.get("n", 0) >= 12 else None
            if r is not None and abs(r - 1.0) < 0.15:
                self.floor_z, self.floor_pitch, self.pitch_t, self.floor_n, self.z_note = z, pitch, t, 5, ""
                return "", 1.0
            if r is None or abs(k * r - 1.0) > 0.2:
                self.z_note = (f"depth camera: the floor is {z:.2f} m below it, depth.z_m says {ref:.2f} m. Either the camera stands higher / lower than set or all its distances "
                               "are wrong by that factor: measure the height, or show it a tag from 1-3 m")
                return None, 1.0
        self.floor_pitch, self.pitch_t = pitch, t
        return WRONG, k

    def depth(self, img, pose, t):
        """img: depth picture (m, 0 or not finite = no value); pose: odometry pose; every NEW picture."""
        if not self.c["enabled"]:
            return ("", "")
        d = np.asarray(img)
        ok = np.isfinite(d) & (d > 0)
        h, w = d.shape
        key = (d.shape, d.tobytes())               # every pixel: a frozen camera repeats them all, a sample of them can be equal by chance on bare floor
        valid = float(ok.mean())
        if key == self.key and valid > 0.0:
            if self._moved(pose, self.key_pose) and not self._perfect_floor(d, ok):
                self.state = ("hold", "the depth picture is frozen: the rover moved and the picture did not change")
            return self.state
        self.key, self.key_pose = key, tuple(pose)
        band, bok = d[int(h * 0.45):, int(w * 0.25):int(w * 0.75)], ok[int(h * 0.45):, int(w * 0.25):int(w * 0.75)]
        frac = float(bok.mean())
        blind = valid < self.c["min_valid"] or (frac < self.c["band_min"] and self.ref > 4.0 * self.c["band_min"])
        if blind:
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

    @staticmethod
    def _perfect_floor(d, ok):
        """Nothing but floor, flat to 2 mm in every pixel: only a simulated camera without noise delivers that, and there the picture stays the
        same while the rover drives (2026-12-23: every large flat Webots arena ended in "frozen"). A real picture has noise and holes, so a
        real frozen picture still stops the rover."""
        v, u = np.nonzero(ok & (d < 2.0))
        if len(v) < 50 or ok[int(d.shape[0] * 0.75):].mean() < 0.5:
            return False
        z = d[v, u].astype(float)
        A = np.stack([np.ones(len(z)), u / d.shape[1], v / d.shape[0]], 1)         # a plane: 1/z is linear in the pixel
        k = np.linalg.lstsq(A * (z * z)[:, None], z, rcond=None)[0]                # weight z^2: the residual is in metres of z
        return bool(k[2] > 0.5 and np.abs((A @ k) * z * z - z).max() < 0.002)      # k[2]: nearer towards the bottom = floor, not a wall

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
    def encoder_scale(self, ds, dth, v_cmd, w_cmd, dyaw, dt):
        """The wheels suddenly count double: twice the way at the SAME command, twice the turn for the same IMU turn. ds, dth: as counted. -> distance counted
        too much before this was noticed (m). enc_k: divide by this. Only 'too much' is judged: too little is a slipping or blocked wheel.
        The command alone says nothing (the real rover drove 2.3 x as fast as told), only a jump of the ratio does. A turn alone
        raises no alarm: slipping wheels also turn twice as far as the IMU says (Webots 2026-12-25: 1.26 and 0.54 rad/s). It confirms or takes back what
        a straight run found. A stretch with (nearly) standing wheels is no reference: one gave the factor 2680206."""
        c = self.c
        if not c["enabled"] or dt <= 0:
            return 0.0
        # turning on the spot, 20 deg at a time. The first word: fixed wheels skid, but always about the same (healthy runs: +-10 %)
        if abs(v_cmd) < 0.03 and dyaw is not None and (abs(w_cmd) > 0.15 or (self.pivot and abs(dyaw) > 0.1 * dt)):
            self.pivot = [0.0, 0.0] if self.pivot is None else self.pivot
            self.pivot[0] += dth
            self.pivot[1] += dyaw
            if abs(self.pivot[1]) > 0.35:
                q, self.pivot = self.pivot[0] / self.pivot[1], None
                ref = float(np.median(self.pivots)) if len(self.pivots) >= 2 else None
                if ref is None or q < 1.25 * ref:
                    if q > c["enc_ref_min"]:
                        self.pivots.append(q)
                    self.enc_k, self.enc_sure, self.fast = 1.0, True, []         # counts right (again), or the rover really drives faster
                elif self.enc_k != 1.0 and c["enc_jump"] * ref < q <= c["enc_max"] * ref:
                    self.enc_sure = True
                    self.enc_k = q / ref if abs(q / ref / self.enc_k - 1.0) < 0.3 else self.enc_k          # (another factor: this turn slipped as well)
        else:
            self.pivot = None
        if abs(v_cmd) < 0.06 or abs(w_cmd) > 0.1 + abs(v_cmd) or (self.run and abs(v_cmd - self.run[1]) > 0.15 * abs(self.run[1])):
            self.run = None
            return 0.0
        self.run = [0.0, v_cmd, 0.0, 0.0] if self.run is None else self.run
        self.run[0] += dt
        if self.run[0] < 0.6:                                     # speeding up
            return 0.0
        self.run[2] += ds
        self.run[3] += v_cmd * dt
        if abs(self.run[3]) < 0.08:
            return 0.0
        q, way = self.run[2] / self.run[3], self.run[2]
        self.run[2] = self.run[3] = 0.0
        same = [r for v, r in self.runs if abs(v - v_cmd) < 0.15 * abs(v_cmd)]
        if len(same) < 12:                                        # 1 m at this command
            if self.enc_k == 1.0 and q > c["enc_ref_min"]:
                self.runs.append((v_cmd, q))
            return 0.0
        fastest = q / float(np.percentile(same, 90))              # against its fast stretches: up a slope and then on flat ground is no jump
        q /= float(np.median(same))
        if fastest > c["enc_jump"] and q <= c["enc_max"] and self.enc_k == 1.0:
            self.fast.append((q, way))
            if len(self.fast) >= 2:
                self.enc_k, self.enc_sure = self.fast[-1][0], False          # (the first one may hold a part from before the jump)
                back, self.fast = sum(f[1] for f in self.fast) * (1.0 - 1.0 / self.enc_k), []
                return back
        elif q < 1.25:
            self.fast = []
            if self.enc_k != 1.0:
                self.enc_k, self.enc_sure = 1.0, True             # counts as before again
            if q * float(np.median(same)) > c["enc_ref_min"]:
                self.runs.append((v_cmd, q * float(np.median(same))))
        elif self.enc_k == 1.0 and fastest < 1.25:                # as its fast stretches: the slow ones (a stalled wheel, a slope) must not stay the reference
            self.fast = []
            self.runs.append((v_cmd, q * float(np.median(same))))
        return 0.0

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

    def encoder_side(self, d4, r, track_m, dyaw_imu, vo_speed, dt):
        """'left' / 'right' when no wheel of that side counts although the side moves, else ''. Its wheels standing still would turn the rover by
        (way of the other side) / track; the IMU sees no turn (driving straight) or much more of one (turning on the spot). A track that is
        really blocked turns the rover, or the camera sees it stand still: then the stall check decides as before. Until the side counts again."""
        if not self.c["enabled"] or d4 is None:
            return self.side_dead
        way = [r * (d4[0] + d4[2]) / 2.0, r * (d4[1] + d4[3]) / 2.0]
        still = [max(abs(d4[0]), abs(d4[2])) < 1e-4, max(abs(d4[1]), abs(d4[3])) < 1e-4]
        if self.side_dead:
            k = 0 if self.side_dead == "left" else 1
            self.side_n += 0.0 if still[k] else abs(way[k])
            if self.side_n > 0.1:
                self.side_dead, self.side_s, self.side_yaw = "", [0.0, 0.0], 0.0
            return self.side_dead
        if not (still[0] or still[1]) or (self.side_s[0] and not still[1]) or (self.side_s[1] and not still[0]):      # both count, or the sides changed
            self.side_s, self.side_yaw = [0.0, 0.0], 0.0
            return ""
        if still[0] and still[1] or dyaw_imu is None:
            return ""
        k = 0 if still[0] else 1                    # the silent side
        v = abs(way[1 - k]) / dt if dt > 0 else 0.0
        if vo_speed is not None and v > 0.03 and abs(way[1 - k] / track_m) > 2.0 * abs(dyaw_imu) and abs(vo_speed) < 0.3 * v:
            self.side_s, self.side_yaw = [0.0, 0.0], 0.0             # neither turning nor driving: stuck, not a dead encoder
            return ""
        self.side_s[1 - k] += way[1 - k]
        self.side_yaw += dyaw_imu
        want = (self.side_s[1] - self.side_s[0]) / track_m
        if abs(self.side_s[1 - k]) > self.c["side_way_m"] and abs(want) > 0.15 and not 0.25 < self.side_yaw / want < 1.6 and self.side_yaw / want > -0.25:
            self.side_dead, self.side_n = "left" if k == 0 else "right", 0.0
        return self.side_dead
