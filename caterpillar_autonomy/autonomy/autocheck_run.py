"""Automatic check, the driving part (self-test step 'auto_check'): stand still 3 s, turn 10 deg left, 20 deg right, back, drive 0.3 m forward,
judge it with autocheck.judge(), ask before every correction, repeat to prove it, take back what does not help.

Motion: only through core.override (the dashboard's drive command), so the navigator is off and SafetySupervisor stays last. A guard runs in
every control tick (SelfTest.notify): a motion that goes the wrong way ends after 4 deg / 4 cm, one that cannot be seen after 0.5 s, all others by a
time limit that also sits in the override itself. E-stop, CH5, a lost link and every Stop button end the whole check. No tag in view = no motion.
Settings: applied live only after the operator confirms (SelfTest.fix), saved only by 'Save fixes' like every other calibration."""
import collections
import copy
import math
import time

import numpy as np

from . import autocheck as ac
from .depth import DepthProcessor
from .mathutil import wrap
from .mixer import sim_hw
from .tagdepth import sample_from_obs


class Stopped(Exception):
    """The operator (or the safety chain) ended the check: str(e) says who."""


class Measure:
    """Collects what the sensors say, tick by tick (tick() runs in the control loop: cheap), and boils it down to rests and moves."""

    def __init__(self, app, lim):
        self.app, self.lim = app, lim
        c = app.core
        self.pic = ac.PictureMotion(c.cam.hfov)
        self.images = collections.deque(maxlen=4)
        self.depths = collections.deque(maxlen=40)
        self.tags, self.enc, self.head, self.gyro, self.vo, self.scans, self.pics, self.cmd = ([] for _ in range(8))
        self.cam_t, self.depth_t, self.acc, self.imu_t = [], [], [], []
        self.wz = [0.0, 0.0, 0.0]
        self.cmd_xy = [0.0, 0.0]
        self.yaw_acc, self._yaw, self._img, self._obs_t, self._depth_t, self._vo, self._smp_t, self._t = 0.0, None, None, None, None, None, None, None
        self.enc_raw = True
        self._floors = None               # ((t0, t1), floor fits)

    # ---- in the control loop
    def tick(self):
        app, c = self.app, self.app.core
        fr = app.last_frame
        if fr is None:
            return
        t = fr.t
        dt = 0.0 if self._t is None else max(0.0, min(0.5, t - self._t))
        self._t = t
        self.cmd_xy = [self.cmd_xy[0] + c.v_prev * dt, self.cmd_xy[1] + c.w_prev * dt]
        self.cmd.append((t, *self.cmd_xy))
        raw = (fr.aux.get("enc") or {}).get("raw")
        w = raw if raw is not None else (None if fr.aux.get("enc") else fr.wheels)
        if w is not None and len(w) == 4:
            self.enc_raw = raw is not None
            self.enc.append((t, tuple(float(x) for x in w)))
        if c.f["imu"]:
            self._imu(c, fr)
        ref = c.last_frame_ref
        if ref is not None and ref[1] is not self._img:
            self._img = ref[1]
            self.cam_t.append(t)
            self.images.append((t, ref[1]))
        if c._obs_t is not None and c._obs_t != self._obs_t:
            self._obs_t = c._obs_t
            for o in c.obs_all:
                if o.cam_xyz and len(o.corners_px) == 4:
                    self.tags.append((t, o.id, tuple(o.cam_xyz), o))
        dt_ = getattr(c, "_depth_t", None)
        if dt_ is not None and dt_ != self._depth_t and c.last_depth is not None:
            self._depth_t = dt_
            self.depth_t.append(t)
            self.depths.append((t, c.last_depth, [o for o in c.obs_all if o.cam_xyz and len(o.corners_px) == 4]))
        if c.vo is not None and c.vo.last is not self._vo:
            self._vo = c.vo.last
            self.vo.append((t, tuple(float(x) for x in c.vo.pose), bool(c.vo.last["ok"])))
        if fr.lidar is not None and fr.lidar_new:
            self.scans.append((t, fr.lidar.xy))

    def _imu(self, c, fr):
        for s in (fr.imu_batch if fr.imu_batch else ([fr.imu] if fr.imu is not None else [])):
            ts = float(s.t)
            if self._smp_t is not None and ts <= self._smp_t:
                continue
            if s.gyro is not None:
                g = c.imu.mount.vec(s.gyro) * float(c.cfg["imu"].get("gyro_scale", 1.0))
                if self._smp_t is not None and ts - self._smp_t < 0.3:
                    self.wz = [self.wz[k] + float(g[k]) * (ts - self._smp_t) for k in range(3)]
                self.gyro.append((fr.t, tuple(self.wz)))
            if s.acc is not None:
                self.acc.append((fr.t, tuple(float(x) for x in c.imu.mount.vec(s.acc))))
            self.imu_t.append(fr.t)
            self._smp_t = ts
        if c.imu.raw is not None and c.imu.fresh(fr.t):
            y = c.imu.raw
            if self._yaw is not None:
                self.yaw_acc += wrap(y - self._yaw)
            self._yaw = y
            self.head.append((fr.t, self.yaw_acc))
            if not self.imu_t or self.imu_t[-1] < fr.t and fr.imu is None:            # an adapter that gives only a heading
                self.imu_t.append(fr.t)

    def work(self):
        """Picture work, in the step's own thread."""
        while self.images:
            t, img = self.images.popleft()
            self.pic.add(img)
            self.pics.append((t, self.pic.deg, self.pic.zoom, self.pic.pairs))

    # ---- afterwards
    @staticmethod
    def _med(rows, t0, t1, k=None):
        v = [r[1] if k is None else r[1:] for r in rows if t0 <= r[0] <= t1]
        return None if not v else np.median(np.array(v, float), axis=0)

    def tag_rows(self, tid, t0, t1):
        return [r for r in self.tags if r[1] == tid and t0 <= r[0] <= t1]

    def rest(self, t0, t1):
        """Everything at one standstill."""
        r = dict(t0=t0, t1=t1, tags={})
        for tid in {x[1] for x in self.tags if t0 <= x[0] <= t1}:
            rows = self.tag_rows(tid, t0, t1)
            if len(rows) >= 3:
                p = np.array([x[2] for x in rows])
                r["tags"][tid] = dict(p=np.median(p, axis=0), sd=p.std(axis=0) / math.sqrt(len(p)), n=len(p), spread=p.std(axis=0), o=rows[-1][3])
        r["head"], r["gyro"] = self._med(self.head, t0, t1), self._med(self.gyro, t0, t1)
        r["enc"], r["pic"] = self._med(self.enc, t0, t1), self._med(self.pics, t0, t1, k=1)
        r["cmd"] = self._med(self.cmd, t0, t1, k=1)
        vo = [x for x in self.vo if x[0] <= t1]
        r["vo"] = vo[-1][1] if vo else None
        sc = [x for x in self.scans if t0 <= x[0] <= t1]
        r["scan"] = sc[-1][1] if sc else None
        return r

    def floors(self, t0, t1):
        """The floor in up to 9 depth pictures of a standstill."""
        if self._floors is None or self._floors[0] != (t0, t1):
            dp, out, frames = DepthProcessor(self.app.cfg), [], [d for d in list(self.depths) if t0 <= d[0] <= t1]
            for _, d, _ in frames[:: max(1, len(frames) // 8)]:
                f = dp.fit_floor(d, prior_pitch_deg=10.0, max_angle_deg=40.0)      # wide, but a wall (the one the tag hangs on) is no floor
                if f:
                    out.append(f)
                self.work()
            self._floors = ((t0, t1), out)
        return self._floors[1]

    def still(self, r, main):
        """The passive measurements of the first 3 s."""
        t0, t1 = r["t0"], r["t1"]
        app, c, dur = self.app, self.app.core, max(t1 - t0, 0.1)
        rate = lambda ts: sum(t0 <= t <= t1 for t in ts) / dur                        # noqa: E731
        out = dict(cam_hz=rate(self.cam_t), depth_hz=rate(self.depth_t), lidar_hz=rate([s[0] for s in self.scans]), imu_hz=rate(self.imu_t),
                   gyro_bias=None, imu_up=None, floor=[], tag_ratio=None)
        g = [x for x in self.gyro if t0 <= x[0] <= t1]
        if len(g) > 10 and g[-1][0] - g[0][0] > 1.0:
            out["gyro_bias"] = (g[-1][1][2] - g[0][1][2]) / (g[-1][0] - g[0][0])
        a = self._med(self.acc, t0, t1)
        if a is not None and np.linalg.norm(a) > 5.0:
            out["imu_up"] = float(a[2] / np.linalg.norm(a))
        ratios, frames = [], [d for d in list(self.depths) if t0 <= d[0] <= t1]             # list(): the control loop goes on adding pictures
        out["floor"] = self.floors(t0, t1)
        for t, d, obs in frames:
            ratios += [x for x in (self._ratio(o, d) for o in obs if o.id == main) if x]
        if len(ratios) >= 3:
            out["tag_ratio"] = float(np.median(ratios))
        return out

    def _ratio(self, o, d):
        """Tag distance by its size / by the depth camera."""
        c = dict(self.app.cfg.get("tagdepth") or {}, min_range_m=0.4, max_range_m=5.0)
        try:
            s, _ = sample_from_obs(o, d, self.app.core.cam, c)
        except (KeyError, TypeError, ValueError):
            return None
        return None if s is None else s["ratio"]

    def _range_depth(self, main, r):
        q = [self._ratio(o, d) for t, d, obs in list(self.depths) if r["t0"] <= t <= r["t1"] for o in obs if o.id == main]
        q = [x for x in q if x]
        return float(np.median(q)) if len(q) >= 2 else None

    def move(self, a, b, main, driving=False):
        """What happened between two standstills a and b, judged by the tag `main`."""
        cc = self.app.cfg["camera"]
        mv = dict(turn=None, move=None, imu=None, gyro=None, enc=None, lidar=None, vo=None, pic_pairs=0, move_depth=None, axis=None, cmd_m=0.0)
        diff = lambda k: None if a[k] is None or b[k] is None else np.asarray(b[k]) - np.asarray(a[k])      # noqa: E731
        d = diff("cmd")
        if d is not None:
            mv["cmd_m"], mv["cmd_deg"] = float(d[0]), math.degrees(float(d[1]))
        d = diff("pic")
        if d is not None:
            mv["pic_deg"], mv["pic_zoom"], mv["pic_pairs"] = float(d[0]), float(d[1]), int(d[2])
        d = diff("head")
        if d is not None:
            mv["imu"] = math.degrees(float(d))
        d = diff("gyro")
        if d is not None:
            mv["gyro"] = math.degrees(float(d[2]))
        d = diff("enc")
        if d is not None:
            mv["enc"] = [float(x) for x in d]
        ta, tb = a["tags"].get(main), b["tags"].get(main)
        if ta and tb:
            pa, pb = ac.tag_xy(ta["p"], cc), ac.tag_xy(tb["p"], cc)
            mv["turn"], mv["move"] = tag_motion(pa, pb, driving)
            ra, rb = self._range_depth(main, a), self._range_depth(main, b)
            if ra and rb:
                qa, qb = ac.tag_xy(ta["p"] / ra, cc), ac.tag_xy(tb["p"] / rb, cc)
                mv["move_depth"] = tag_motion(qa, qb, driving)[1]
            if driving and abs(mv["move"]) > 0.05:
                p, y = ac.camera_axis(ta["p"], tb["p"], mv["imu"] if mv["imu"] is not None else 0.0, float(cc["x_m"]))
                n = abs(mv["move"])
                off = abs(float(tb["p"][1] / tb["p"][2]))
                sd = math.degrees(math.hypot(math.hypot(ta["sd"][1], tb["sd"][1]), (off + math.tan(math.radians(abs(p)))) * math.hypot(ta["sd"][2], tb["sd"][2])) / n)
                mv["axis"] = (p, y, sd)
        if a["scan"] is not None and b["scan"] is not None:
            mv["lidar"] = ac.scan_motion(a["scan"], b["scan"], mv["turn"] or 0.0) or ac.scan_motion(a["scan"], b["scan"], -(mv["turn"] or 0.0))
        if a["vo"] is not None and b["vo"] is not None:
            va, vb = a["vo"], b["vo"]
            dx, dy = vb[0] - va[0], vb[1] - va[1]
            n = [x[2] for x in self.vo if a["t1"] < x[0] <= b["t0"]]
            mv["vo"] = (math.cos(va[2]) * dx + math.sin(va[2]) * dy, math.degrees(wrap(vb[2] - va[2])), sum(n), len(n))
        return mv


def tag_motion(pa, pb, driving=False):
    """(turn deg + = left, forward m) of the rover from one tag seen before (pa) and after (pb), robot frame. A turn on the spot leaves the range
    as it is. While driving, the tag also wanders sideways by itself: that part is taken off."""
    ra, rb, ba, bb = math.hypot(*pa), math.hypot(*pb), math.atan2(pa[1], pa[0]), math.atan2(pb[1], pb[0])
    d = (ra - rb) / max(0.5, math.cos(0.5 * (ba + bb)))
    if driving:
        ba = math.atan2(pa[1], pa[0] - d)
    return math.degrees(wrap(ba - bb)), d


UNSET = {"encoders.invert": [False] * 4, "imu.yaw_sign": 1.0, "imu.gyro_scale": 1.0, "lidar.yaw_deg": 0.0}      # what a missing setting means


class AutoCheck:
    def __init__(self, st, step):
        self.st, self.s, self.app = st, step, st.app
        self.lim = ac.limits(self.app.cfg)
        self.m = None
        self.mine = None                  # the override this check put in (anything else there = somebody pressed Stop)
        self.goal = None                  # the running motion: dict(kind, ...), read by the guard
        self.stopped = ""
        self.pending = []                 # corrections applied but not proven yet: [(name, [paths])]
        self.history = []

    # ------------------------------------------------------------------ every control tick
    def tick(self):
        """Runs in the control loop. It must never raise."""
        try:
            self._watch()
            if self.m is not None:
                self.m.tick()
            if self.goal is not None:
                self._guard(self.goal)
        except Exception as e:                                       # noqa: BLE001  a broken check stops the rover, not the control loop
            self.stopped = self.stopped or f"internal error {e!r}"
            self._halt()

    def _watch(self):
        c, fr = self.app.core, self.app.last_frame
        why = ("E-stop" if c.estop or (fr is not None and fr.estop) else
               "manual control (CH5)" if fr is not None and fr.manual else
               "the link to the motor board was lost" if fr is not None and not fr.link_ok else
               "a mission was started" if c.mission.running else
               "Stop" if self.mine is not None and c.override is not self.mine else "")
        if why and not self.stopped:
            self.stopped = why
            self._halt()

    def _halt(self):
        self.goal = None
        c = self.app.core
        if self.mine is not None and c.override is self.mine:
            c.override = None
        self.mine = None

    def _end(self, g, why):
        """This motion is over: zero command, the check goes on."""
        g["stop"] = why
        g["t_stop"] = self.app.core.t_prev or 0.0
        self.goal = None
        self.mine = self.app.core.override = (0.0, 0.0, 1e18)

    def _guard(self, g):
        c, lim, m = self.app.core, self.lim, self.m
        t = c.t_prev or 0.0
        if c.safety.info.get("limit") in ("pivot blocked", "obstacle ahead", "obstacle behind", "blind ahead", "lidar stale") or c.safety.hold:
            g["blocked"] = c.safety.hold or c.safety.info["limit"]
        rows = [r for r in m.tags[-12:] if r[1] == g["tag"] and r[0] >= g["t0"]][-3:]
        seen = rows[-1][0] if rows else g["t0"]
        if t - seen > lim["tag_lost_s"]:
            return self._end(g, "the tag was lost")
        if t - g["t0"] > g["max_s"]:
            return self._end(g, "time limit")
        if not rows:
            return None
        cc = self.app.cfg["camera"]
        now = np.median(np.array([ac.tag_xy(r[2], cc) for r in rows]), axis=0)
        turn, move = tag_motion(g["from"], now, g["kind"] == "forward")
        g["turn"], g["move"] = turn, move
        if g["kind"] == "forward":
            if move >= g["goal"] - lim["forward_lead_m"]:
                return self._end(g, "done")
            if move <= -lim["wrong_move_m"]:
                return self._end(g, "it drove backwards")
            if abs(turn) >= 25.0 or abs(turn) >= 1.5 * lim["wrong_turn_deg"] and not ac.veers(g):          # a veer is not a wrong wiring
                return self._end(g, "it turned")
        else:
            way = turn * (1.0 if g["goal"] > 0 else -1.0)
            if way >= abs(g["goal"]) - lim["turn_lead_deg"]:
                return self._end(g, "done")
            if way <= -lim["wrong_turn_deg"]:
                return self._end(g, "it turned the other way")
            if abs(move) >= lim["wrong_move_m"] and abs(move) / lim["wrong_move_m"] > abs(turn) / lim["wrong_turn_deg"]:
                return self._end(g, "it drove instead of turning")
        return None

    # ------------------------------------------------------------------ motions
    def _sleep(self, sec, until=None):
        end = self.st.now() + sec
        while self.st.now() < end:
            if self.stopped:
                raise Stopped(self.stopped)
            if until is not None and until():
                return
            self.m.work()
            self.st.sleep(0.03)
        if self.stopped:
            raise Stopped(self.stopped)

    def _rest(self, sec):
        t0 = self.st.now()
        self._sleep(sec)
        self.m.work()
        return self.m.rest(t0, self.st.now())

    def _do(self, kind, goal, start, tag, sign=1.0):
        """One motion and the standstill after it. goal: deg (+ = left) or m. sign = -1: the motors are known to turn the other way."""
        lim, c = self.lim, self.app.core
        t = self.st.now()
        max_s = min(lim["forward_max_s"], 2.5 * goal / lim["forward_mps"]) if kind == "forward" else \
            min(2.0 * lim["turn_max_s"], 1.0 + 2.5 * math.radians(abs(goal)) / lim["turn_rate"])
        g = dict(kind=kind, goal=goal, tag=tag, t0=t, max_s=max_s, stop="", blocked="", **{"from": ac.tag_xy(start["tags"][tag]["p"], self.app.cfg["camera"])})
        if kind == "forward":
            ov = (lim["forward_mps"], 0.0, t + max_s + 0.3)
        else:
            w = math.copysign(lim["turn_rate"], goal) * sign
            ov = (0.0, w, t + max_s + 0.3, self.st._turn_pwm())
        with self.app.lock:
            if self.stopped or c.estop or c.override not in (None, self.mine):
                raise Stopped(self.stopped or "another drive command")
            self.mine = c.override = ov
            self.goal = g
        self._sleep(max_s + 1.0, until=lambda: g["stop"])
        if not g["stop"]:
            with self.app.lock:
                self._end(g, "time limit")
        self._sleep(lim["settle_s"])
        return g, self._rest(lim["rest_s"])

    def _pass(self):
        """One complete run. -> (measurements for judge(), settings used)."""
        lim, app = self.lim, self.app
        with app.lock:                                                  # hold the rover still from here on; a Stop button removes this and is noticed
            self.mine = app.core.override = (0.0, 0.0, 1e18)
            self.m = m = Measure(app, lim)
        r0 = self._rest(lim["still_s"])
        main, why = self._pick_tag(r0)
        out = dict(rest=m.still(r0, main), left=None, right=None, forward=None, no_motion=why, arena=None)
        rests = [(r0, 0.0)]
        if main is not None:
            # First towards the tag: a drive with one side reversed ends 11 deg to the side, and 10 deg more took the tag out of the picture,
            # so the second run could not confirm a right correction (5 of 8 tries).
            x, y = ac.tag_xy(r0["tags"][main]["p"], app.cfg["camera"])
            at = math.degrees(math.atan2(y, x))
            s1, one, two = (-1.0, "right", "left") if at < -5.0 else (1.0, "left", "right")
            self._say(f"turning a little {one}")
            g1, r1 = self._do("turn", s1 * lim["turn_deg"], r0, main)
            out[one] = A = self._moved(r0, r1, main, g1)
            if A["turn"] is not None:
                rests.append((r1, A["turn"]))
                self._say(f"turning a little {two}")
                off = s1 * A["turn"] if abs(A["turn"]) < 25 and abs(at) <= 5.0 else 0.0           # it began beside the tag: not past it again
                g2, r2 = self._do("turn", -s1 * (lim["turn_deg"] + max(0.0, off)), r1, main)
                out[two] = B = self._moved(r1, r2, main, g2)
                if B["turn"] is not None:
                    rests.append((r2, A["turn"] + B["turn"]))
                    r3 = self._back(out, r2, main, A["turn"] + B["turn"])
                    if r3 is not None:
                        self._say("driving a little forward")
                        rng = math.hypot(*ac.tag_xy(r3["tags"][main]["p"], app.cfg["camera"]))
                        g4, r4 = self._do("forward", min(lim["forward_m"], rng - lim["keep_from_tag_m"]), r3, main)
                        out["forward"] = self._moved(r3, r4, main, g4, True)
        with app.lock:
            self._halt()
        out["arena"] = self._arena(rests)
        return out

    def _camera_upright(self, r):
        """True when the depth camera sees the floor below itself and the colour picture comes from the same device, not turned by a setting:
        then a tag on its head was only hung that way."""
        cfg, lim = self.app.cfg, self.lim
        if self.app.core.depth is None or cfg["camera"].get("rotate_180") or not self.settings()["one_camera"]:
            return False
        good = [f for f in self.m.floors(r["t0"], r["t1"]) if f["rms"] <= lim["floor_rms_m"] and lim["pitch_range"][0] <= f["pitch_deg"] <= lim["pitch_range"][1]
                and lim["height_range"][0] <= f["z_m"] <= lim["height_range"][1]]
        return len(good) >= 3

    def _pick_tag(self, r):
        cc, lim = self.app.cfg["camera"], self.lim
        best, why = None, "no tag in view: put one 1.5-3 m straight ahead. Nothing was moved"
        for tid, x in r["tags"].items():
            p = ac.tag_xy(x["p"], cc)
            rng, b = math.hypot(*p), abs(math.degrees(math.atan2(p[1], p[0])))
            c = x["o"].corners_px
            if not ac.upright(c) and not (ac.on_its_head(c) and self._camera_upright(r)):
                note = "the tag stands on its head or on its side in the picture: the tag or the camera is mounted turned (camera.rotate_180). The data cannot tell which. Nothing was moved"
            elif not lim["tag_min_m"] <= rng <= lim["tag_max_m"]:
                note = f"tag {tid} is {rng:.1f} m away: 1.5-3 m are needed. Nothing was moved"
            elif b > lim["tag_max_bearing_deg"]:
                note = f"tag {tid} stands {b:.0f} deg to the side: point the rover at it. Nothing was moved"
            elif x["spread"][2] > 0.02 * rng or x["n"] < 8:
                note = f"tag {tid} is not seen steadily (a person holding it? too dark?). Nothing was moved"
            else:
                if best is None or rng < best[1]:
                    best = (tid, rng)
                continue
            if best is None:
                why = note
        return (None, why) if best is None else (best[0], "")

    def _moved(self, a, b, main, g, driving=False):
        mv = self.m.move(a, b, main, driving)
        mv["stop"], mv["blocked"] = g["stop"], g["blocked"]
        return mv

    def _back(self, out, r2, main, off):
        """Point at the tag again before driving (with the turn direction just learned). None = no forward drive possible."""
        a, b = ac.response(out["left"], self.lim), ac.response(out["right"], self.lim)
        if abs(off) > 5.0 and (a, b) in (("L", "R"), ("R", "L")):
            g, r3 = self._do("turn", -off, r2, main, sign=1.0 if a == "L" else -1.0)
            return r3 if main in r3["tags"] else None
        return r2

    def _arena(self, rests):
        """Every tag seen, in the frame of the first standstill (the turns are on the spot): {id: (x, y, range)}."""
        cc, acc = self.app.cfg["camera"], collections.defaultdict(list)
        for r, turn in rests:
            a = math.radians(turn)
            for tid, x in r["tags"].items():
                p = ac.tag_xy(x["p"], cc)
                acc[tid].append((math.cos(a) * p[0] - math.sin(a) * p[1], math.sin(a) * p[0] + math.cos(a) * p[1], math.hypot(*p)))
        return {k: tuple(float(q) for q in np.median(np.array(v), axis=0)) for k, v in acc.items()}

    # ------------------------------------------------------------------ settings
    def settings(self):
        cfg, c = self.app.cfg, self.app.core
        f, cc, dc, ec = c.f, cfg["camera"], cfg["depth"], cfg["encoders"]
        same = str(cc.get("source")) == "realsense" or (abs(cc["z_m"] - dc["z_m"]) < 0.05 and abs(cc["pitch_deg"] - dc["pitch_deg"]) < 1.0)
        raw = self.m.enc_raw
        return dict(hw=sim_hw(cfg), imu_on=bool(f["imu"]), yaw_sign=float(cfg["imu"]["yaw_sign"]), gyro_scale=float(cfg["imu"].get("gyro_scale", 1.0)),
                    enc_on=bool(f["encoders"]), enc_raw=raw, enc_min=10.0 if raw else 0.05, enc_invert=(list(ec.get("invert") or []) + [False] * 4)[:4],
                    enc_swap=bool(ec.get("swap_sides", False)), cpr=float(ec["counts_per_rev"]) if ec.get("counts_per_rev") else None,
                    wheel_r=float(cfg["robot"]["wheel_radius_m"]), depth_on=c.depth is not None, lidar_on=bool(f["lidar"]), vo_on=c.vo is not None,
                    depth_pitch=float(dc["pitch_deg"]), depth_z=float(dc["z_m"]), cam_pitch=float(cc["pitch_deg"]), cam_z=float(cc["z_m"]),
                    cam_yaw=float(cc.get("yaw_deg", 0.0)), one_camera=same, tag_size=float(cfg["vision"]["tag_size_m"]), hfov_deg=math.degrees(c.cam.hfov),
                    lidar_mirror=bool(cfg["lidar"].get("mirror", False)), lidar_yaw=float(cfg["lidar"].get("yaw_deg", 0.0)), markers=dict(cfg["markers"]))

    def _judge(self, m):
        v = ac.judge(m, self.settings(), self.lim)
        w = self.app.cfg.get("_world")
        for x in v:
            if "tag" in x:                                             # write the position in the coordinates of the arena file
                tg = x.pop("tag")
                at = lambda a, b: "(%.2f, %.2f)" % (tuple(w.i2d(a, b)) if w is not None else (a, b))        # noqa: E731
                x["text"] = x["text"].format(pos=at(tg["x"], tg["y"]), file=at(tg["file_x"], tg["file_y"]))
        self.history.append(v)
        self.s["data"] = dict(self.s["data"], verdicts=v, runs=[{x["name"]: x["state"] for x in h} for h in self.history])
        for x in v:
            if x["state"] in (ac.WRONG, ac.WARNING):
                self.app.core._event(f"automatic check: {x['name']}: {x['text']}", "WARN", "selftest")
        return v

    def _say(self, text):
        self.s["msg"] = f"run {len(self.history) + 1}: {text}"

    def _apply(self, v):
        for x in v:
            if x["state"] == ac.WRONG and x["fixes"]:
                self.pending.append((x["name"], list(x["fixes"])))
                for path, val in x["fixes"].items():
                    self.st.fix(path, val)

    def _take_back(self, names=None):
        """Undo corrections that were not proven (names=None: all of them)."""
        for name, paths in list(self.pending):
            if names is None or name in names:
                for p in paths:
                    ch = next((c for c in self.s["changes"] if c["path"] == p and c["state"] == "applied"), None)
                    self.st.discard(p)
                    if ch is not None and ch["before"] is None:           # discard() leaves a setting alone that was not set before
                        self.app.set_param(p, None if p == "encoders.counts_per_rev" else False if isinstance(ch["after"], bool) else copy.deepcopy(UNSET.get(p)), persist=False)
                self.pending.remove((name, paths))

    # ------------------------------------------------------------------ the step
    def run(self):
        from .selftest import FAIL, PASS, SKIPPED, WARN
        c = self.app.core
        if not c.f["camera"]:
            return SKIPPED, "needs the camera (stage 1 or higher)"
        if not c.f["motion"]:
            return SKIPPED, "motion is off (stage 0)"
        a = self.st.ask("Automatic check, about 20 s: the rover stands still, turns about 10 deg LEFT and RIGHT and drives 0.3 m FORWARD, slowly, by itself. "
                        "Wheels on the FLOOR, 1 m free all round (also behind: the directions may be wrong), a tag upright 1.5-3 m straight ahead, nobody in "
                        "view, E-stop in your hand. CH5, E-stop and Cancel stop it.", ("Start", "Skip"))
        if a != "Start":
            return SKIPPED, "skipped"
        notes = []
        self.st.on_tick = self.tick
        try:
            v = self._judge(self._pass())
            for n in range(int(self.lim["max_rounds"])):
                fx = ac.proposals(v)
                if not fx:
                    break
                lst = ", ".join(f"{k} = {x}" for k, x in fx.items())
                self.st.on_tick = None                                  # nothing moves while the question is open
                if self.st.ask(f"{ac.summary(v)}. PROPOSED: {lst}. Apply (not saved yet) and check again? The rover makes the same small moves: same free floor, same tag.",
                               ("Apply and check again", "Keep the old values")) != "Apply and check again":
                    notes.append(f"proposed, not applied: {lst}")
                    break
                self._apply(v)
                self.st.on_tick = self.tick
                self.stopped, self.mine = "", None
                after = self._judge(self._pass())
                back, why = ac.compare(v, after)
                self._take_back(back)
                notes += why
                kept = [p for _, ps in self.pending for p in ps]
                self.pending = []
                if kept:
                    notes.append("proven by the second run: " + ", ".join(kept) + ". Press 'Save fixes' to keep them")
                v = after
                if back:
                    break
        except Stopped as e:
            self._take_back()
            return SKIPPED, f"stopped: {e}. Corrections that were not proven yet are taken back", self.s["data"]
        except BaseException:
            self._take_back()
            raise
        finally:
            self.st.on_tick = None
            with self.app.lock:
                self._halt()
        states = [x["state"] for x in v]
        need = [x for x in v if x["name"] in ("Motor directions", "IMU", "Encoders", "Camera angle") and x["state"] == ac.UNKNOWN]
        status = FAIL if ac.WRONG in states else (WARN if ac.WARNING in states or need or any("taken back" in t for t in notes) else PASS)
        return status, ". ".join([ac.summary(v)] + notes), dict(self.s["data"], notes=notes, when=time.strftime("%H:%M:%S"))
