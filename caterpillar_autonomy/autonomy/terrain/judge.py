"""The slow half of the floor map in a process of its own: traversability + ground classes of the WHOLE map (2 times a second, 10-25 ms on the laptop, 2-4 times
that on a Jetson). The control loop hands over a copy of the map and takes the answer when it is there (runtime.TerrainRuntime._judge_global). A thread would not
do: many short array steps hold Python's lock, the control loop would wait all the same (route.py, 2026-12-25).

Only PLANNING data goes this way (planner mask, route, speed cap, "is this plain floor"). The safety stop points come from the local map, on the control thread."""
import os
import time

from . import classes as K
from .elevation import ElevationMap
from .traversability import Traversability


def judge_map(cfg_terrain, tc, risk, res, origin, layers):
    """The same two steps as on the control thread, on a copy of the map: (Traversability.export(), classes). layers = h, var, seen, edge_n."""
    m = ElevationMap.blank(res, origin, layers["h"].shape, tc)
    for k, v in layers.items():
        setattr(m, k, v)
    m = m.despeckled()
    trav = Traversability({"terrain": cfg_terrain})
    trav.update(m, None, risk)
    return trav.export(), K.classify(m, trav, tc)


def _setup():
    import signal

    import cv2
    signal.signal(signal.SIGINT, signal.SIG_IGN)            # Ctrl+C ends the parent, which ends this process
    cv2.setNumThreads(1)                                    # one core, not all of them
    if hasattr(os, "nice"):
        os.nice(5)                                          # the control loop goes first


class JudgeWorker:
    """One worker process and at most one job in it. Never blocks the caller."""

    def __init__(self):
        import multiprocessing
        self._pool = multiprocessing.get_context("spawn").Pool(1, initializer=_setup)
        self._hello = self._pool.apply_async(time.time)      # answered when the process has started and imported everything it needs
        self._job, self.t0 = None, 0.0

    @property
    def ready(self):
        return self._hello.ready()

    @property
    def busy_s(self):
        """Seconds the present job has taken so far; None = no job."""
        return None if self._job is None else time.perf_counter() - self.t0

    def submit(self, *job):
        self._job, self.t0 = self._pool.apply_async(judge_map, job), time.perf_counter()

    def result(self):
        """The finished answer (once), None while there is none. Raises what went wrong in the worker."""
        if self._job is None or not self._job.ready():
            return None
        job, self._job = self._job, None
        return job.get()

    def close(self):
        self._pool.terminate()

    def __del__(self):                                      # a core dropped without close() leaves no process behind
        try:
            self.close()
        except Exception:                                   # noqa: BLE001
            pass
