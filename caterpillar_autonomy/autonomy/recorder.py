"""Record every control tick (sensor frame + command) and read it back for replay.

A recording is a folder  recordings/<YYYYmmdd_HHMMSS>_<profile>_stage<N>/  with
  meta.json   profile, stage, config snapshot (without the live world object), git revision, platform, start time
  ticks.pkl   a pickle stream: one dict per control tick
              {"f": <SensorFrame fields; image -> JPEG bytes when the image is new, else None>, "cmd": {v, w, ...},
               "pose": [x, y, yaw] or None, "node": navigator node, "mission": mission state}
Writing happens on a background thread with a bounded queue (the control loop only hands over references); when the disk
cannot keep up, ticks are DROPPED and counted, never waited for. `record.max_mb` stops a recording that grows too large.

Replay: `RecordingReader(path)` yields (SensorFrame, record) in order; `adapters/replay_io.ReplayIO` serves them to an App
(dashboard on a recording: main_replay.py) and `tools/replay.py` runs a fresh core over them offline and compares.
"""
import dataclasses
import json
import os
import pickle
import queue
import subprocess
import threading
import time

import numpy as np

from .types import SensorFrame

FORMAT = 1


def _git_rev(root):
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=root, capture_output=True, text=True, timeout=3).stdout.strip()
    except Exception:
        return ""


def _jsonable_cfg(cfg):
    out = {}
    for k, v in cfg.items():
        if k.startswith("_"):
            continue                                     # the live WorldMap object
        out[k] = v
    return json.loads(json.dumps(out, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else str(o)))


def _aux_safe(aux):
    """aux carries simulator hooks (functions); keep only what pickles."""
    out = {}
    for k, v in (aux or {}).items():
        try:
            pickle.dumps(v)
            out[k] = v
        except Exception:
            pass
    return out


class Recorder:
    def __init__(self, base_dir, cfg, profile, note=""):
        rc = cfg.get("record", {}) or {}
        self.quality = int(rc.get("jpeg_quality", 80))
        self.max_bytes = float(rc.get("max_mb", 4000)) * 1e6
        self.image_every = max(1, int(rc.get("image_every_n", 1)))      # keep every Nth NEW camera image (1 = all)
        name = time.strftime("%Y%m%d_%H%M%S") + f"_{profile}_stage{cfg.get('stage', 0)}"
        self.path = os.path.join(base_dir, name)
        os.makedirs(self.path, exist_ok=True)
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        meta = dict(format=FORMAT, profile=profile, stage=cfg.get("stage"), created=time.strftime("%Y-%m-%d %H:%M:%S"), note=note,
                    git=_git_rev(root), cfg=_jsonable_cfg(cfg))
        try:
            from .hostinfo import info
            meta["platform"] = info()
        except Exception:
            pass
        with open(os.path.join(self.path, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=1, default=str)
        self.f = open(os.path.join(self.path, "ticks.pkl"), "wb")
        self.q = queue.Queue(maxsize=int(rc.get("queue", 400)))
        self.ticks = self.images = self.dropped = 0
        self.bytes = 0
        self.error = ""
        self.active = True
        self._img_n = 0
        self.t0 = time.time()
        self.th = threading.Thread(target=self._loop, daemon=True, name="recorder")
        self.th.start()

    def add(self, frame, cmd, pose=None, node=None, mission=None):
        """Called by the control loop: never blocks, never raises."""
        if not self.active:
            return
        keep_img = False
        if frame.image is not None and frame.image_new:
            self._img_n += 1
            keep_img = (self._img_n - 1) % self.image_every == 0
        try:
            self.q.put_nowait((frame, keep_img, dict(v=float(cmd.v), w=float(cmd.w), mech_action=cmd.mech_action, mech_seq=cmd.mech_seq,
                                                     pwm_override=cmd.pwm_override, reason=cmd.reason),
                               None if pose is None else [float(p) for p in pose[:3]], node, mission))
        except queue.Full:
            self.dropped += 1
        except Exception as e:
            self.error = repr(e)

    def _encode(self, frame, keep_img):
        d = {}
        for fl in dataclasses.fields(SensorFrame):
            v = getattr(frame, fl.name)
            if fl.name == "image":
                v = None
                if keep_img:
                    import cv2
                    ok, buf = cv2.imencode(".jpg", frame.image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                    v = buf.tobytes() if ok else None
                    self.images += 1
            elif fl.name == "aux":
                v = _aux_safe(v)
            d[fl.name] = v
        d["image_new"] = bool(keep_img)
        return d

    def _loop(self):
        last_flush = time.time()
        while True:
            try:
                item = self.q.get(timeout=0.5)
            except queue.Empty:
                if not self.active:
                    break
                continue
            if item is None:
                break
            try:
                frame, keep_img, cmd, pose, node, mission = item
                rec = dict(f=self._encode(frame, keep_img), cmd=cmd, pose=pose, node=node, mission=mission)
                b = pickle.dumps(rec, protocol=4)
                self.f.write(b)
                self.bytes += len(b)
                self.ticks += 1
                if time.time() - last_flush > 1.0:
                    self.f.flush()
                    last_flush = time.time()
                if self.bytes > self.max_bytes:
                    self.error = f"stopped at record.max_mb ({self.max_bytes / 1e6:.0f} MB)"
                    self.active = False
                    break
            except Exception as e:                       # a bad tick must not stop the recording
                self.error = repr(e)
        try:
            self.f.flush()
            self.f.close()
        except Exception:
            pass

    def close(self):
        if self.th.is_alive():
            self.active = False
            try:
                self.q.put(None, timeout=2.0)
            except queue.Full:
                pass
            self.th.join(timeout=10.0)

    def status(self):
        return dict(active=self.active, path=self.path, name=os.path.basename(self.path), ticks=self.ticks, images=self.images,
                    mb=round(self.bytes / 1e6, 1), dropped=self.dropped, queued=self.q.qsize(), secs=round(time.time() - self.t0, 1),
                    error=self.error)


class RecordingReader:
    """Iterate a recording: (SensorFrame, record dict). Images are decoded; a tick without a new image carries the last one
    (image_new False), as the live adapters do."""

    def __init__(self, path):
        self.path = path
        with open(os.path.join(path, "meta.json"), encoding="utf-8") as f:
            self.meta = json.load(f)

    def __iter__(self):
        import cv2
        last_img = None
        with open(os.path.join(self.path, "ticks.pkl"), "rb") as f:
            while True:
                try:
                    rec = pickle.load(f)
                except (EOFError, pickle.UnpicklingError):
                    return                                # end, or a half-written last tick
                d = dict(rec["f"])
                jpg = d.pop("image", None)
                if jpg is not None:
                    last_img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    d["image_new"] = True
                else:
                    d["image_new"] = False
                known = {fl.name for fl in dataclasses.fields(SensorFrame)}
                fr = SensorFrame(**{k: v for k, v in d.items() if k in known})
                fr.image = last_img
                yield fr, rec

    def count(self):
        return sum(1 for _ in self._raw())

    def _raw(self):
        with open(os.path.join(self.path, "ticks.pkl"), "rb") as f:
            while True:
                try:
                    yield pickle.load(f)
                except (EOFError, pickle.UnpicklingError):
                    return


def list_recordings(base_dir):
    out = []
    try:
        names = sorted(os.listdir(base_dir), reverse=True)
    except OSError:
        return out
    for n in names:
        p = os.path.join(base_dir, n)
        if os.path.isfile(os.path.join(p, "meta.json")):
            try:
                sz = os.path.getsize(os.path.join(p, "ticks.pkl"))
            except OSError:
                sz = 0
            out.append(dict(name=n, mb=round(sz / 1e6, 1)))
    return out
