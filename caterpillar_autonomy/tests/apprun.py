"""Run a full App (core + self-test + tuner + pattern + dashboard plumbing) on the kinematic simulator in a background
thread, faster than real time. Used by the tool tests and by tools/run_part.py."""
import os
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.app import App  # noqa: E402
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from tests.harness import test_overrides  # noqa: E402


class SimApp:
    def __init__(self, stage=5, overrides=None, start=None, seed=0, speed=20.0, dt=0.05, clutter=False):
        ov = deep_merge(test_overrides(start, clutter), overrides or {})
        ov.setdefault("dashboard", {})["enabled"] = False
        self.cfg = load_config(profile="webots", stage=stage, overrides=ov)
        self.io = SimIO(self.cfg, seed=seed, start=start)
        self.app = App(self.cfg, self.io, profile="webots", log_dir=tempfile.mkdtemp(prefix="cat_logs_"), overrides=ov)
        self.dt, self.speed = dt, speed
        self._run = False
        self.thread = None

    @property
    def core(self):
        return self.app.core

    @property
    def sim(self):
        return self.io.sim

    def start(self):
        self._run = True
        self.thread = threading.Thread(target=self._loop, daemon=True, name="simapp")
        self.thread.start()
        return self

    def _loop(self):
        while self._run:
            t0 = time.time()
            self.io.advance(self.dt)
            self.app.tick()
            time.sleep(max(0.0, self.dt / self.speed - (time.time() - t0)))

    def wait_sim(self, sec, until=None, wall_timeout=120):
        """Wait `sec` seconds of SIMULATION time (or until `until()` is true)."""
        t_end = self.io.t + sec
        w_end = time.time() + wall_timeout
        while self.io.t < t_end and time.time() < w_end:
            if until and until():
                return True
            time.sleep(0.01)
        return bool(until and until())

    def wait_thread(self, th_attr, wall_timeout=180):
        w_end = time.time() + wall_timeout
        while time.time() < w_end:
            th = th_attr()
            if th is None or not th.is_alive():
                return True
            time.sleep(0.05)
        return False

    def stop(self):
        self._run = False
        if self.thread:
            self.thread.join(timeout=5)
        self.app.logger.close()
