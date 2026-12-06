"""The vision-language model advisor hosted by the ground station (PLAN_v9 S8, AI_LAN.md).

The rover with `ai.backend: ground_station` asks no model itself. It only says in its state (`ai.want`) which questions it would ask right now
(marker while searching, hazard while the mission runs, narrate). This thread asks the model about the newest camera frame the mirror holds
(the frame's rover capture time `img_t` goes with the answer) and sends every answer back as `{"cmd": "hint", ...}` over the authenticated
telemetry socket. The rover judges the hint's age with `img_t` in its own time against ai.max_age_s (core.ai_inject): no clocks to sync, advisory only,
the safety supervisor is untouched. Which model: `ai.ground_station.backend` of the rover's config (same spec as ai.backend), or a backend object."""
import math
import threading
import time

from autonomy.ai.advisor import TASKS, VlmAdvisor
from autonomy.ai.backends import make_backend


class GsAdvisor:
    def __init__(self, mirror, backend=None, poll_s=0.1, clock=time.monotonic):
        self.m, self.backend, self.poll_s, self.clock = mirror, backend, float(poll_s), clock
        self.adv = None
        self.sent = self.errors = 0
        self.last_error = ""
        self.last_img_t = None
        self._run = False
        self._cfg_id = None

    def start(self):
        self._run = True
        threading.Thread(target=self._loop, daemon=True, name="gs-advisor").start()
        return self

    def stop(self):
        self._run = False
        if self.adv is not None:
            self.adv.close()

    def active(self):
        c = self.m.cfg
        ai = (c or {}).get("ai") or {}
        return bool(self.m.connected and ai.get("enabled") and ai.get("backend") == "ground_station")

    def _ensure(self):
        """(Re)build the advisor when the rover's ai config changed (its own copy of the config: backend = the ground station's model)."""
        ai = self.m.cfg["ai"]
        key = (repr(sorted((k, repr(v)) for k, v in ai.items())), id(self.m.cfg))
        if self.adv is not None and key == self._cfg_id:
            return
        if self.adv is not None:
            self.adv.close()
        gs = ai.get("ground_station") or {}
        be = self.backend or make_backend(gs.get("backend", "ollama:qwen2.5vl:3b"), dict(ai, **{k: v for k, v in gs.items() if k != "backend"}))
        self.adv = VlmAdvisor(dict(ai, backend="ground_station-hosted-here"), self.m.core.cam.hfov, log=self._log, backend=be)
        self._cfg_id = key

    def _log(self, text, level="INFO", cat="ai", **kw):
        if level in ("WARN", "ERROR"):
            self.last_error = str(text)

    def _loop(self):
        while self._run:
            time.sleep(self.poll_s)
            try:
                if not self.active():
                    continue
                self._ensure()
                self._step()
            except Exception as e:                                    # advisory: never fatal, shown in status()
                self.errors += 1
                self.last_error = repr(e)

    def _step(self):
        now = self.clock()
        frames = list(self.m.frames)
        want = (self.m.st.get("ai") or {}).get("want") or {}
        if frames:
            img_t, img = frames[-1]
            for task in TASKS:
                if want.get(task) and self.adv.due(task, now):
                    self.last_img_t = img_t
                    self.adv.submit(task, img, img_t, now)             # Advice.t = the frame's rover capture time
                    break
        for a in self.adv.poll(now):
            if a.error:
                self.errors += 1
                self.last_error = a.error
                continue
            self.m.send(dict(cmd="hint", task=a.task, img_t=a.t, seen=bool(a.seen), conf=a.conf, ms=a.ms,
                             bearing_deg=None if a.bearing is None else math.degrees(a.bearing), free=a.free, near=a.near, obstacle=a.obstacle, text=a.text))
            self.sent += 1

    def status(self):
        return dict(active=self.active(), sent=self.sent, errors=self.errors, last_error=self.last_error, last_img_t=self.last_img_t,
                    model=self.adv.be.describe() if self.adv is not None else None)
