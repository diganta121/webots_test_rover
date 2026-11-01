import cv2
import numpy as np
from pupil_apriltags import Detector

class AprilTagVision:
    """Multi-pass detector. Filter passes on one frame are fused, then temporally confirmed."""
    def __init__(self, family, tag_size_m, camera_params, min_votes=2, max_disagreement=0.15, confirm_frames=3):
        self.detector = Detector(families=family, nthreads=2, quad_decimate=1.0,
                                 quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25)
        self.tag_size = float(tag_size_m)
        self.camera_params = tuple(float(x) for x in camera_params)
        self.min_votes = int(min_votes)
        self.max_disagreement = float(max_disagreement)
        self.confirm_frames = int(confirm_frames)
        self._streak = {}

    @staticmethod
    def variants(frame):
        if frame.ndim == 3 and frame.shape[2] == 4:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGRA2GRAY)
        elif frame.ndim == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        else:
            gray = frame.copy()
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
        adaptive = cv2.adaptiveThreshold(clahe, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                         cv2.THRESH_BINARY, 31, 5)
        blur = cv2.GaussianBlur(gray, (0, 0), 1.2)
        sharp = cv2.addWeighted(gray, 1.7, blur, -0.7, 0)
        return [gray, clahe, adaptive, sharp]

    def detect(self, frame):
        # Group pose estimates by ID. A filter vote is not treated as an independent camera frame.
        groups = {}
        for img in self.variants(frame):
            try:
                detections = self.detector.detect(img, estimate_tag_pose=True,
                    camera_params=self.camera_params, tag_size=self.tag_size)
            except Exception:
                detections = []
            for d in detections:
                if d.pose_t is None or d.pose_R is None:
                    continue
                pose = np.asarray(d.pose_t, dtype=float).reshape(3)
                groups.setdefault(int(d.tag_id), []).append((pose, float(getattr(d, 'decision_margin', 0.0)), d))
        fused = {}
        for tag_id, items in groups.items():
            poses = np.array([x[0] for x in items])
            med = np.median(poses, axis=0)
            consistent = [x for x in items if np.linalg.norm(x[0] - med) <= self.max_disagreement]
            if len(consistent) < self.min_votes:
                continue
            # Prefer the highest decision-margin detection among consistent filter passes.
            best = max(consistent, key=lambda x: x[1])[2]
            self._streak[tag_id] = self._streak.get(tag_id, 0) + 1
            fused[tag_id] = {
                'tag': best, 'votes': len(consistent), 'passes': len(items),
                'confirmed': self._streak[tag_id] >= self.confirm_frames,
                'pose_t': np.asarray(best.pose_t, dtype=float).reshape(3),
                'decision_margin': float(getattr(best, 'decision_margin', 0.0))
            }
        for tag_id in list(self._streak):
            if tag_id not in fused:
                self._streak[tag_id] = 0
        return fused
