"""Robust AprilTag detection. Never average camera-relative poses across robot motion."""
from collections import defaultdict
from types import SimpleNamespace
import cv2
import numpy as np
from pupil_apriltags import Detector

class AprilTagVision:
    def __init__(self, family, tag_size_m, camera_params, min_votes=1,
                 max_disagreement=0.25, confirm_frames=1, average_frames=1,
                 dropout_hold_frames=1):
        self.detector = Detector(families=family, nthreads=2, quad_decimate=1.0,
            quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25)
        self.tag_size = float(tag_size_m)
        self.camera_params = tuple(float(x) for x in camera_params)
        self.max_disagreement = float(max_disagreement)
        self.dropout_hold_frames = max(0, int(dropout_hold_frames))
        self.last_result = {}
        self.misses = defaultdict(int)
        self.last_seen_ids = []

    @staticmethod
    def variants(frame):
        if frame.ndim == 3 and frame.shape[2] == 4:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGRA2GRAY)
        elif frame.ndim == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        else:
            gray = frame.copy()
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
        blur = cv2.GaussianBlur(gray, (0, 0), 1.0)
        sharpen = cv2.addWeighted(gray, 1.5, blur, -0.5, 0)
        bright = cv2.convertScaleAbs(gray, alpha=1.12, beta=10)
        # Adaptive threshold is deliberately last: it can damage the AprilTag bit grid.
        adaptive = cv2.adaptiveThreshold(clahe, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                         cv2.THRESH_BINARY, 31, 5)
        return [("gray", gray), ("clahe", clahe), ("sharpen", sharpen),
                ("bright", bright), ("adaptive", adaptive)]

    def detect(self, frame):
        grouped = defaultdict(list)
        seen = set()
        variants = self.variants(frame)
        for pass_name, image in variants:
            try:
                found = self.detector.detect(image, estimate_tag_pose=True,
                    camera_params=self.camera_params, tag_size=self.tag_size)
            except Exception as exc:
                print(f"[VISION][WARN] {pass_name}: {exc}")
                continue
            for d in found:
                tid = int(d.tag_id)
                seen.add(tid)
                if d.pose_t is None or d.pose_R is None:
                    continue
                margin = float(getattr(d, 'decision_margin', 0.0))
                grouped[tid].append((margin, d, pass_name))

        self.last_seen_ids = sorted(seen)
        result = {}
        for tid, candidates in grouped.items():
            # Pick the highest-quality pose from this image. Do not average poses
            # from different filters: thresholding changes corners and pose bias.
            candidates.sort(key=lambda x: x[0], reverse=True)
            best_margin, best, best_pass = candidates[0]
            pose_t = np.asarray(best.pose_t, dtype=float).reshape(3)
            pose_R = np.asarray(best.pose_R, dtype=float).reshape(3, 3)
            tag = SimpleNamespace(tag_id=tid, pose_t=pose_t.reshape(3, 1),
                                  pose_R=pose_R, corners=np.asarray(best.corners))
            result[tid] = {
                'tag': tag, 'pose_t': pose_t, 'pose_R': pose_R,
                'corners': np.asarray(best.corners), 'votes': len(candidates),
                'passes': len(variants), 'average_frames': 1,
                'decision_margin': best_margin, 'best_pass': best_pass,
                'confirmed': True, 'fresh': True, 'held': False
            }
            self.last_result[tid] = result[tid]
            self.misses[tid] = 0

        # Very short hold only for display/control continuity; held poses are stale.
        for tid, last in list(self.last_result.items()):
            if tid in result:
                continue
            self.misses[tid] += 1
            if self.misses[tid] <= self.dropout_hold_frames:
                held = dict(last)
                held['held'] = True
                held['fresh'] = False
                held['tag'] = SimpleNamespace(tag_id=tid,
                    pose_t=np.asarray(held['pose_t']).reshape(3, 1),
                    pose_R=held['pose_R'], corners=held['corners'])
                result[tid] = held
        return result
