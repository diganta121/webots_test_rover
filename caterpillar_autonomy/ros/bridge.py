"""Glue between the pure rules (guard.py / messages.py) and a running `App`. Still no ROS import: the ROS node only moves strings
between DDS and this class, so everything here is tested against a real simulator `App` on any machine.

Safety notes (stack invariants, caterpillar_autonomy/CLAUDE.md):
* Nothing here writes a drive command to the adapter. A GUI drive pulse becomes `core.override`, which the core runs through
  the navigator-less path and then the SafetySupervisor, exactly like the dashboard's drive pad. The supervisor stays last.
* A failure while carrying out an accepted action stops the mission and ends any declared attempt; the exception never escapes.
"""
import collections
import json
import os
import time

from . import guard as G
from . import messages as M

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Bridge:
    def __init__(self, app, ros_cfg, clock=time.monotonic, wall=time.time):
        self.app = app
        self.cfg = ros_cfg
        self.clock, self.wall = clock, wall
        self.guard = G.CommandGuard(float(ros_cfg["link_timeout_s"]), bool(ros_cfg["stop_mission_on_link_loss"]))
        self.seq = 0
        self._sent = collections.deque()               # (monotonic time, bytes) for the link-rate readout
        self._decl_err = False
        path = str(ros_cfg["declaration_log"])
        self.declaration_path = path if os.path.isabs(path) else os.path.join(ROOT, path)

    # ------------------------------------------------------------------ incoming
    def handle_heartbeat(self, text, t=None):
        t = self.clock() if t is None else t
        ok, d = M.parse_json(text)
        if ok and M.heartbeat_valid(d):
            self.guard.heartbeat(t, bool(d.get("hands_free")))
            return True
        return False

    def handle_command(self, text, t=None):
        """One command message in, one ack dict out. Never raises."""
        t = self.clock() if t is None else t
        ok, c = M.parse_command(text, float(self.cfg["drive_max_v"]), float(self.cfg["drive_max_w"]), float(self.cfg["drive_pulse_s"]))
        if not ok:
            return M.build_ack(None, None, False, c)
        d = self.guard.evaluate(c, t)
        err = ""
        if d.accepted:
            err = self._execute(d.actions, c, t)
        self._flush_declarations()
        if err:
            return M.build_ack(c["seq"], c["cmd"], False, err)
        return M.build_ack(c["seq"], c["cmd"], d.accepted, d.reason)

    def step(self, t=None):
        """Once per loop (the node calls it at a few Hz): link loss, attempt end by the mission."""
        t = self.clock() if t is None else t
        try:
            state = self.app.core.mission.state
        except Exception:
            state = None
        actions = self.guard.poll(t, state)
        if actions:
            self._execute(actions, None, t)
        self._flush_declarations()

    # ------------------------------------------------------------------ actions
    def _execute(self, actions, cmd, t):
        app = self.app
        try:
            for a in actions:
                if a == G.ACT_ESTOP:
                    app.command("estop")                       # core.emergency + adapter.emergency_stop
                elif a == G.ACT_CLEAR_ESTOP:
                    app.command("clear_estop")
                elif a == G.ACT_START:
                    app.command("start")
                elif a == G.ACT_STOP:
                    app.command("stop")
                elif a == G.ACT_RETRY:
                    app.command("retry")
                elif a == G.ACT_CANCEL_DRIVE:
                    with app.lock:
                        app.core.override = None
                elif a == G.ACT_DRIVE:
                    app.command("drive", dict(v=cmd["v"], w=cmd["w"], sec=cmd["sec"]))
                elif a == G.ACT_RECORD:
                    app.command("record", dict(on=cmd["on"]))
            return ""
        except Exception as e:                                  # never let a failed action leave the rover running on a half state
            try:
                app.command("stop")
            except Exception:
                pass
            self.guard.abort_attempt(t, "action_failed")
            return f"action failed: {e!r}"

    # ------------------------------------------------------------------ outgoing
    def telemetry(self, t=None):
        t = self.clock() if t is None else t
        app = self.app
        with app.lock:
            status = dict(app.core.status)
            trail = list(app.core.trail)
            health = dict(app.health or {})
        self.seq += 1
        tel = M.build_telemetry(status, health, self.guard.state(t), self.wall(), self.seq, trail, int(self.cfg["trail_points"]))
        tel["tx_kbps"] = round(self.link_kbps(t), 1)
        tel["max_kbps"] = self.cfg["max_link_kbps"]
        return M.encode(tel)

    def world(self):
        try:
            with self.app.lock:
                w = self.app.world_json()
            return M.encode(M.build_world(w))
        except Exception as e:                                  # the map is a convenience: never stop telemetry for it
            self.app.core._event(f"ros world json failed: {e!r}", "WARN", "core")
            return None

    def camera_jpeg(self):
        """JPEG bytes of the camera view (with the dashboard's overlay boxes) at `ros.camera_jpeg_quality`, or None."""
        try:
            import cv2
            from autonomy.dashboard import render_camera
            with self.app.lock:
                img = render_camera(self.app)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(self.cfg["camera_jpeg_quality"])])
            return buf.tobytes() if ok else None
        except Exception as e:
            self.app.core._event(f"ros camera frame failed: {e!r}", "WARN", "core")
            return None

    def ack_text(self, ack):
        return M.encode(ack)

    # ------------------------------------------------------------------ link rate / declaration log
    def note_sent(self, n_bytes, t=None):
        t = self.clock() if t is None else t
        self._sent.append((t, int(n_bytes)))
        self._trim(t)

    def _trim(self, t, window=10.0):
        while self._sent and t - self._sent[0][0] > window:
            self._sent.popleft()

    def link_kbps(self, t=None, window=10.0):
        """Average rate the wrapper itself sent over the last `window` s (kilobits per second). Counts payload bytes only: the DDS
        overhead is extra, so measure the real figure on the router before trusting it (docs/ROS_GUI_PLAN.md phase 3)."""
        t = self.clock() if t is None else t
        self._trim(t, window)
        return M.estimate_kbps(sum(n for _, n in self._sent), window)

    def _flush_declarations(self):
        recs = self.guard.drain_declarations()
        if not recs:
            return
        for r in recs:
            self.app.core._event(f"declaration: {r['kind']} {r['detail']}", "WARN" if r["kind"] in ("estop", "link_lost") else "INFO", "safety")
        try:
            os.makedirs(os.path.dirname(self.declaration_path), exist_ok=True)
            with open(self.declaration_path, "a", encoding="utf-8") as f:
                for r in recs:
                    f.write(json.dumps(dict(r, wall=round(self.wall(), 3))) + "\n")
        except OSError as e:
            if not self._decl_err:                              # say it once; the judges' record is also in the run log events
                self._decl_err = True
                self.app.core._event(f"cannot write the declaration log {self.declaration_path}: {e!r}", "WARN", "core")
