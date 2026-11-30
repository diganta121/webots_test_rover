"""Intel RealSense (D4xx / D435i ...) colour + aligned depth.  pip install pyrealsense2
Same interface as the webcam wrapper (.frame .id .ok) plus .depth (float32 metres, downsampled) and its intrinsics.

Found on the rover (D435i):
* colour runs at camera.width / height / fps (what the vision stack is tuned for, 1280x720 on the hardware profile); if the device
  refuses that mode, depth.realsense.width / height is used instead and the adapter lists the size mismatch ONCE.
* the depth stream is ALWAYS started when the device has one, and `depth_on` (set by the adapter every frame from depth.enabled)
  decides whether frames are aligned and handed over. The dashboard depth switch rebuilds the core but keeps the camera, so a
  stream that was only started when depth was on at connect time never came.
* `intr` = the colour stream's factory intrinsics (w, h, fx, fy, cx, cy): the core uses them instead of camera.hfov_rad (the webcam's
  field of view, about 19 % off for the RealSense colour lens) unless a calibration file is set.
"""
import threading
import time

import numpy as np


class RealSenseCamera:
    def __init__(self, cfg):
        import pyrealsense2 as rs                                  # optional dependency
        self.rs = rs
        self.c = cfg["depth"]["realsense"]
        self.cc = cfg["camera"]
        self.depth_on = bool(cfg["depth"]["enabled"])
        self.stride = int(self.c.get("stride", 2))                 # aligned depth (colour size) -> every 2nd pixel; DepthProcessor strides again
        self.note = ""                                             # why there is no depth (shown in the problems list)
        self.frame, self.id, self.ok = None, 0, False
        self.frame_t = self.last_t = None                          # last_t: heartbeat for the worker watchdog (adapter.heartbeats)
        self.fps, self.restarts = 0.0, 0
        self.backend, self.decode_ms = "librealsense", 0.0
        self.depth, self.depth_id, self.depth_intr = None, 0, None
        self.error = ""
        self.cap = self                                          # so code that checks cam.cap.isOpened() works
        self._start()                                            # raises when no mode works (adapter: "camera failed: ...")
        self._run = True
        threading.Thread(target=self._loop, daemon=True, name="realsense").start()

    def _start(self):
        """Start a pipeline: colour at camera.width/height/fps with depth, then without depth, then the same at depth.realsense size."""
        rs, c, cc = self.rs, self.c, self.cc
        tries = []
        for (w, h, fps) in ((cc["width"], cc["height"], cc.get("fps", c["fps"])), (c["width"], c["height"], c["fps"])):
            for depth in (True, False):
                if (w, h, fps, depth) not in tries:
                    tries.append((w, h, fps, depth))
        last = None
        for (w, h, fps, depth) in tries:
            pipe = rs.pipeline()
            conf = rs.config()
            if c.get("serial"):
                conf.enable_device(c["serial"])
            conf.enable_stream(rs.stream.color, int(w), int(h), rs.format.bgr8, int(fps))
            if depth:
                conf.enable_stream(rs.stream.depth, int(c["width"]), int(c["height"]), rs.format.z16, int(c["fps"]))
            try:
                prof = pipe.start(conf)
            except RuntimeError as e:                              # "Couldn't resolve requests": mode not supported / no device
                last = e
                continue
            break
        else:
            raise last
        self.pipe, self.has_depth = pipe, depth
        self.note = "" if depth else f"RealSense: no depth stream could be started ({last!r}): depth is off"
        self.align = rs.align(rs.stream.color) if depth else None
        self.depth_scale = prof.get_device().first_depth_sensor().get_depth_scale() if depth else 0.001
        ci = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intr = (int(ci.width), int(ci.height), float(ci.fx), float(ci.fy), float(ci.ppx), float(ci.ppy))
        self.color_intr = (ci.fx, ci.fy, ci.ppx, ci.ppy, ci.width, ci.height)
        self.actual = dict(width=int(ci.width), height=int(ci.height), fps=int(fps), fourcc="BGR8", depth=bool(depth))

    @property
    def index(self):
        return None

    def isOpened(self):
        return True

    def _restart(self):
        """librealsense never recovers a pipeline whose device dropped off USB (loose cable, brown-out): stop it and start a new one.
        Retried every second while it fails; the error stays in the problems list meanwhile."""
        try:
            self.pipe.stop()
        except Exception:
            pass
        try:
            self._start()
            self.restarts += 1
            return True
        except Exception as e:
            self.error = f"{self.error} (restart failed: {e!r})" if self.error else f"restart failed: {e!r}"
            return False

    def _loop(self):
        bad_since = None
        while self._run:
            try:
                fr = self.pipe.wait_for_frames(2000)
                t = time.monotonic()
                want = self.has_depth and self.depth_on
                if want:
                    fr = self.align.process(fr)
                col = np.asanyarray(fr.get_color_frame().get_data())
                if self.last_t is not None and t > self.last_t:
                    self.fps = 0.9 * self.fps + 0.1 / (t - self.last_t) if self.fps else 1.0 / (t - self.last_t)
                self.frame, self.frame_t, self.last_t, self.id, self.ok = col, t, t, self.id + 1, True
                if want:
                    d = np.asanyarray(fr.get_depth_frame().get_data()).astype(np.float32) * self.depth_scale
                    d[d <= 0] = np.nan                               # 0 = no return
                    s = max(1, self.stride)
                    small = d[::s, ::s]                              # nearest: never mixes a near and a far pixel
                    fx, fy, cx, cy = self.intr[2:]
                    self.depth_intr = (fx / s, fy / s, cx / s, cy / s)
                    self.depth, self.depth_id = small, self.depth_id + 1
                self.error, bad_since = "", None
            except Exception as e:
                self.ok = False
                self.fps = 0.0
                self.error = repr(e)
                now = time.monotonic()
                bad_since = bad_since or now
                if now - bad_since > 0.5 and self._run:
                    if self._restart():
                        bad_since = None
                        continue
                    time.sleep(1.0)
                else:
                    time.sleep(0.1)

    def diagnosis(self):
        """A sentence for the problems list (None when fine)."""
        if self.error:
            return f"RealSense: {self.error}"
        if self.depth_on and not self.has_depth:
            return self.note
        return None

    def close(self):
        self._run = False
        try:
            self.pipe.stop()
        except Exception:
            pass

