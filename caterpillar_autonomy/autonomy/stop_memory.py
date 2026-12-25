"""Two small safety helpers that only ADD stop reasons (found by tools/fuzz_core.py, reports/FUZZ_RESULTS.md, 2026-12-25).

YoloMemory  A camera-only range source (stage 3-4, no LiDAR / depth) cannot see the floor closer than about 1 m (camera z 0.6 m, pitch 12 deg,
            vertical view ~35 deg), and YoloManager drops anything under yolo.min_range_m. A rock seen at 0.9 m therefore vanished from the
            next detection list and the safety extra `yolo:<model>` was replaced by that list: the rock was forgotten 0.1-0.2 s before the stop
            point and the rover touched it (fuzz case 30). YoloMemory keeps what a model saw in the WORLD frame for yolo.memory_s and gives it back
            in the robot frame of now, so the corridor still sees a rock that left the image on the way in.
            A remembered rock is dropped when it is fresh again (seen this frame), when it lies farther ahead than yolo.memory_blind_range_m
            (the camera looks there and found nothing), when it is farther than yolo.memory_radius_m from the robot (a rock beside or behind the rover stays: it can still be swept by a turn), after yolo.memory_s seconds of the rover MOVING, or
            after yolo.memory_still_s in all (time spent standing still does not count: the rock is still there when the rover has stopped for it
            and the camera cannot look at it from 0.5 m; found by the first test run, the rover waited 4 s and drove on).
            A box cut off by the bottom of the picture (`cut`) only says "not farther than this": it stays at about 1 m while the rock comes nearer. It
            never moves a remembered rock away from the rover (fuzz case 30 again: the rover stopped with its nose beside the rock).
            It never removes a point of the current frame: the result is the current list plus remembered items.
BlindWatch  A depth camera that stays blind ("lower image suddenly empty": depth.blind_stop) holds the rover with stop points for as long as it
            is blind. With no fresh LiDAR the mission then sat in GOTO forever with no reason (fuzz row depth_dropout_90). BlindWatch returns a plain
            reason after depth.blind_fault_s so the core can FAULT the mission. The rover stays stopped; the stop row is NOT removed. With a fresh
            LiDAR nothing changes (the LiDAR covers the front, the mission may go on).
Both are pure: no I/O, no threads, easy to test.
"""
import math


class YoloMemory:
    def __init__(self, cfg):
        self.c = cfg["yolo"]
        self.mem = {}                                   # model -> [[x_world, y_world, r, t_seen, moving_age_s], ...]
        self.last = {}                                  # model -> (t, x, y) of the previous update

    def _on(self):
        return float(self.c.get("memory_s", 0.0) or 0.0) > 0.0

    def update(self, model, keep, pose, t):
        """keep = discs of this frame in the robot frame of now (dicts x, y, r); pose = (x, y, yaw) of now. Returns keep + remembered discs."""
        if not self._on():
            return keep
        ttl = float(self.c["memory_s"])
        blind = float(self.c.get("memory_blind_range_m", 1.2))
        radius = float(self.c.get("memory_radius_m", 1.2))
        merge = float(self.c.get("memory_merge_m", 0.25))
        mem = self.mem.setdefault(model, [])
        t_prev, x_prev, y_prev = self.last.get(model, (t, pose[0], pose[1]))
        moving = math.hypot(pose[0] - x_prev, pose[1] - y_prev) > float(self.c.get("memory_move_m", 0.01))
        self.last[model] = (t, pose[0], pose[1])
        for m in mem:
            m[4] += (t - t_prev) if moving else 0.0
        still = float(self.c.get("memory_still_s", 60.0))
        co, si = math.cos(pose[2]), math.sin(pose[2])
        seen = set()                                    # remembered rocks that a cut-off box shows again: they are nearer than it says and stay
        for d in keep:
            wx, wy = pose[0] + co * d["x"] - si * d["y"], pose[1] + si * d["x"] + co * d["y"]
            if d.get("cut"):
                near = [m for m in mem if math.hypot(m[0] - wx, m[1] - wy) <= merge and math.hypot(m[0] - pose[0], m[1] - pose[1]) <= math.hypot(d["x"], d["y"])]
                if near:
                    for m in near:
                        m[4] = 0.0
                        seen.add(id(m))
                    continue
            mem[:] = [m for m in mem if math.hypot(m[0] - wx, m[1] - wy) > merge]       # the new reading replaces the old one of the same rock
            mem.append([wx, wy, float(d["r"]), t, 0.0])
        out = []
        kept = []
        for m in mem:
            dx, dy = m[0] - pose[0], m[1] - pose[1]
            x, y = co * dx + si * dy, -si * dx + co * dy
            if m[4] > ttl or t - m[3] > still or math.hypot(x, y) > radius or (m[3] != t and x >= blind and id(m) not in seen):
                continue
            kept.append(m)
            if m[3] != t:
                out.append(dict(x=x, y=y, r=m[2], kind="rock", conf=1.0, remembered=True))
        mem[:] = kept
        return list(keep) + out

    def clear(self):
        self.mem, self.last = {}, {}


class BlindWatch:
    def __init__(self, cfg):
        self.c = cfg["depth"]
        self.t0 = None
        self.fired = False

    def update(self, t, blind, lidar_fresh):
        """Returns the fault text once when the camera has been blind for depth.blind_fault_s with no fresh LiDAR, else ''."""
        limit = float(self.c.get("blind_fault_s", 0.0) or 0.0)
        if not blind:
            self.t0, self.fired = None, False
            return ""
        if limit <= 0.0 or lidar_fresh:                 # off, or the LiDAR covers the front: no give-up, the stop row stays as it is
            self.t0 = None
            return ""
        if self.t0 is None:
            self.t0 = t
        if not self.fired and t - self.t0 >= limit:
            self.fired = True
            return (f"depth camera blind for {t - self.t0:.0f} s and no fresh LiDAR: nothing in front can be checked, the rover stays stopped "
                    "(something touching the camera? cover / dirt? check the depth camera, then Retry)")
        return ""
