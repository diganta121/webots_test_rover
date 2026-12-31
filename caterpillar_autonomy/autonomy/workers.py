"""Background workers: heavy per-frame work runs off the control loop.

  VisionWorker   orient + AprilTag detection + ground VO + visual gyro for the newest camera frame.
                 mode 'thread'  (rover): a daemon thread; the camera keeps delivering at full rate, the detector takes the
                                newest frame when it is free (older ones are dropped, never queued), results carry the
                                CAPTURE time so the core can move them into the robot frame of "now".
                 mode 'inline'  (simulator / Webots / tests): runs inside submit(); deterministic, same code path.
The AprilTag C library (ctypes) and OpenCV release the GIL while they work, so a thread really runs in parallel
with the control loop; nothing big has to be copied between processes.
"""
import atexit
import threading
import time
import traceback
import weakref

from .channels import Mailbox

_LIVE = weakref.WeakSet()           # workers with a thread, also those of cores that App.rebuild replaced


@atexit.register
def _end_all():
    """Program end: stop every vision thread before Python shuts down. A thread that is still inside OpenCV then ends the program with
    'terminate called without an active exception' and a core dump (exit code 134)."""
    live = list(_LIVE)
    for w in live:
        w.close()
    for w in live:
        w.join()


def keep_alive(spin, alive, log, retries=20, wait_s=0.5, quiet_s=30.0):
    """Call spin() while alive(). A raise is logged and spin() is tried again after a growing wait, at most `retries` times in a row: after
    quiet_s without a raise the count starts again."""
    fails, since = 0, 0.0
    while alive():
        try:
            spin()
        except Exception as e:                           # noqa: BLE001
            if not alive():
                return
            if time.monotonic() - since >= quiet_s:
                fails = 0
            fails += 1
            log(f"thread body failed ({fails}/{retries}): {e!r}")
            if fails > retries:
                log(f"ERROR: thread body gave up after {fails} failures: the thread ends: {e!r}")
                return
            time.sleep(min(wait_s * fails, 5.0))
            since = time.monotonic()                     # the quiet time does not count our own wait


class VisionWorker:
    def __init__(self, fn, mode="inline", name="vision"):
        self.fn, self.mode = fn, mode
        self.results = []
        self.lock = threading.Lock()
        self.busy_ms = 0.0
        self.hz = 0.0                 # finished jobs per second (smoothed)
        self._t_done = None
        self.alive_t = time.monotonic()    # last time the thread went round its loop (heartbeat; idle waits wake it every 0.2 s)
        self.n = 0
        self.dropped = 0
        self.error = ""
        self._run = False
        self._box = None
        if mode == "thread":
            self._box = Mailbox()
            self._run = True
            self._th = threading.Thread(target=self._loop, daemon=True, name=name)
            self._th.start()
            _LIVE.add(self)

    def submit(self, job):
        if self.mode == "thread":
            self._box.put(job)
            self.dropped = self._box.dropped
        else:
            self._do(job)

    def _do(self, job):
        t0 = time.perf_counter()
        try:
            r = self.fn(job)
        except Exception as e:                       # report to the core; the core decides (it logs and keeps going)
            self.error = f"{e!r}"
            r = dict(error=self.error, trace=traceback.format_exc()[-600:], job=job)
        ms = (time.perf_counter() - t0) * 1000.0
        now = time.monotonic()
        if self._t_done is not None and now - self._t_done > 1e-3:
            self.hz += 0.2 * (1.0 / (now - self._t_done) - self.hz)
        self._t_done = now
        self.busy_ms += 0.2 * (ms - self.busy_ms) if self.n else ms
        self.n += 1
        r["ms"] = ms
        with self.lock:
            self.results.append(r)
            if len(self.results) > 8:
                del self.results[:-8]

    def _loop(self):
        while self._run:
            self.alive_t = time.monotonic()
            job = self._box.get(0.2)
            if job is not None and self._run:
                self._do(job)

    def heartbeat_age(self):
        """Seconds since the worker thread last went round its loop (None for the inline mode: nothing to watch)."""
        return (time.monotonic() - self.alive_t) if self.mode == "thread" else None

    def poll(self):
        with self.lock:
            out, self.results = self.results, []
        return out

    def close(self):
        self._run = False

    def join(self, timeout=1.0):
        """Wait for the thread to end (after close()). Python that exits while the thread is inside the tag detector or OpenCV aborts with
        "FATAL: exception not rethrown" and a core dump."""
        if self.mode == "thread" and self._th is not threading.current_thread():
            self._th.join(timeout)
