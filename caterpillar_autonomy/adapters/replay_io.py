"""Adapter that serves a RECORDING (autonomy/recorder.py) instead of sensors: the App and dashboard run on yesterday's rover
run, with the current code and any setting changed. Nothing is driven: commands are only kept (and compared with the recorded
ones in the health panel).

    io = ReplayIO("recordings/20261130_101500_hardware_stage5", speed=1.0)

At the end of the recording the last frame is repeated with `manual=True` (the core then holds the rover still), unless
loop=True (start again).
"""
import math
import time

from autonomy.recorder import RecordingReader


class ReplayIO:
    def __init__(self, path, speed=1.0, loop=False, realtime=True):
        self.path, self.speed, self.loop, self.realtime = path, max(float(speed), 0.01), loop, realtime
        self.reader = RecordingReader(path)
        self.meta = self.reader.meta
        self._it = iter(self.reader)
        self.n = 0
        self.ended = False
        self.last = None
        self.last_rec = None
        self.cmd = None
        self.dv, self.dw, self.cmp_n = 0.0, 0.0, 0
        self._t_wall0 = None
        self._t_rec0 = None
        self.estop = False

    # ------------------------------------------------------------------ adapter interface
    def read_frame(self):
        try:
            fr, rec = next(self._it)
        except StopIteration:
            if self.loop:
                self._it = iter(self.reader)
                self._t_wall0 = None
                return self.read_frame()
            self.ended = True
            fr = self.last
            if fr is None:
                raise RuntimeError(f"recording {self.path} is empty")
            fr.manual = True                                      # hold still at the end
            fr.image_new = False
            fr.lidar_new = False
            fr.depth_new = False
            fr.imu_batch = None
            return fr
        self.n += 1
        if self.realtime:
            now = time.perf_counter()
            if self._t_wall0 is None:
                self._t_wall0, self._t_rec0 = now, fr.t
            wait = (fr.t - self._t_rec0) / self.speed - (now - self._t_wall0)
            if 0 < wait < 2.0:
                time.sleep(wait)
            elif wait >= 2.0 or wait < -2.0:                      # a gap in the recording / we fell behind: re-anchor
                self._t_wall0, self._t_rec0 = now, fr.t
        self.last, self.last_rec = fr, rec
        return fr

    def apply(self, cmd):
        self.cmd = cmd
        r = self.last_rec
        if r and not self.ended:
            self.cmp_n += 1
            self.dv += (cmd.v - r["cmd"]["v"]) ** 2
            self.dw += (cmd.w - r["cmd"]["w"]) ** 2

    def health(self):
        n = max(self.cmp_n, 1)
        return dict(replay=dict(path=self.path, tick=self.n, ended=self.ended, speed=self.speed,
                                rms_dv=round(math.sqrt(self.dv / n), 4), rms_dw=round(math.sqrt(self.dw / n), 4)),
                    problems=["replay finished (holding still)"] if self.ended else [])

    def emergency_stop(self):
        self.estop = True

    def close(self):
        pass

    def rebind(self, cfg):
        pass
