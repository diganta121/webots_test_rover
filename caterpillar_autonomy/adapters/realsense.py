"""Intel RealSense (D4xx / D435i ...) colour + aligned depth.  pip install pyrealsense2
Same interface as the webcam wrapper (.frame .id .ok) plus .depth (float32 metres, downsampled) and its intrinsics."""
import threading
import time

import cv2
import numpy as np


class RealSenseCamera:
    def __init__(self, cfg):
        import pyrealsense2 as rs                                  # optional dependency
        self.rs = rs
        c = cfg["depth"]["realsense"]
        self.want_depth = bool(cfg["depth"]["enabled"])
        self.stride = 4
        self.pipe = rs.pipeline()
        conf = rs.config()
        if c.get("serial"):
            conf.enable_device(c["serial"])
        w, h, fps = c["width"], c["height"], c["fps"]
        conf.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        if self.want_depth:
            conf.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        prof = self.pipe.start(conf)
        self.align = rs.align(rs.stream.color) if self.want_depth else None
        self.depth_scale = prof.get_device().first_depth_sensor().get_depth_scale() if self.want_depth else 0.001
        ci = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.color_intr = (ci.fx, ci.fy, ci.ppx, ci.ppy, ci.width, ci.height)
        self.frame, self.id, self.ok = None, 0, False
        self.depth, self.depth_id, self.depth_intr = None, 0, None
        self.error = ""
        self.cap = self                                          # so code that checks cam.cap.isOpened() works
        self._run = True
        threading.Thread(target=self._loop, daemon=True, name="realsense").start()

    def isOpened(self):
        return True

    def _loop(self):
        while self._run:
            try:
                fr = self.pipe.wait_for_frames(2000)
                if self.align is not None:
                    fr = self.align.process(fr)
                col = np.asanyarray(fr.get_color_frame().get_data())
                self.frame, self.id, self.ok = col, self.id + 1, True
                if self.want_depth:
                    d = np.asanyarray(fr.get_depth_frame().get_data()).astype(np.float32) * self.depth_scale
                    s = self.stride
                    small = cv2.resize(d, (d.shape[1] // s, d.shape[0] // s), interpolation=cv2.INTER_NEAREST)
                    fx, fy, cx, cy, W, H = self.color_intr
                    self.depth_intr = (fx / s, fy / s, cx / s, cy / s)
                    self.depth, self.depth_id = small, self.depth_id + 1
            except Exception as e:
                self.ok = False
                self.error = repr(e)
                time.sleep(0.2)

    def close(self):
        self._run = False
        try:
            self.pipe.stop()
        except Exception:
            pass
