"""3-state pose filter [x, y, yaw] (review item 1).  Prediction comes from encoders when healthy, otherwise
from the command model (a weak fallback).  Corrections: IMU yaw (offset-zeroed on tag sightings) and
known-pose tag sightings with range-dependent noise and a Mahalanobis gate."""
import math

import numpy as np

from .mathutil import wrap


class PoseEKF:
    def __init__(self, cfg):
        self.c = cfg["ekf"]
        self.x = np.zeros(3)
        self.P = np.diag([1e3, 1e3, 1e3])
        self.initialised = False
        self.rejected = 0
        self.accepted = 0
        self.last_tag_t = -1e9

    # ------------------------------------------------------------ prediction
    def predict(self, ds, dth, noise_scale=1.0):
        c = self.c
        th = self.x[2] + dth / 2.0
        self.x[0] += ds * math.cos(th)
        self.x[1] += ds * math.sin(th)
        self.x[2] = wrap(self.x[2] + dth)
        F = np.eye(3)
        F[0, 2] = -ds * math.sin(th)
        F[1, 2] = ds * math.cos(th)
        sd = (c["q_ds_rel"] * abs(ds) + c["q_ds_floor"]) * noise_scale
        st = (c["q_th_rel"] * abs(dth) + c["q_th_floor"]) * noise_scale
        # noise in the (forward, lateral) body axes mapped to world
        cs, sn = math.cos(self.x[2]), math.sin(self.x[2])
        G = np.array([[cs, -sn, 0], [sn, cs, 0], [0, 0, 1]])
        Qb = np.diag([sd * sd, (0.5 * sd) ** 2, st * st])
        self.P = F @ self.P @ F.T + G @ Qb @ G.T

    # ------------------------------------------------------------ updates
    def _update(self, z, R, H, angle_rows):
        y = z - H @ self.x
        for i in angle_rows:
            y[i] = wrap(y[i])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        I = np.eye(3)
        self.P = (I - K @ H) @ self.P @ (I - K @ H).T + K @ R @ K.T

    def update_yaw(self, yaw, sigma=None):
        if not self.initialised:
            return
        s = sigma or self.c["imu_yaw_sigma"]
        self._update(np.array([yaw]), np.array([[s * s]]), np.array([[0, 0, 1.0]]), [0])

    def tag_sigmas(self, rng):
        c = self.c
        return c["tag_sigma_pos0"] + c["tag_sigma_pos_k"] * rng, c["tag_sigma_yaw0"] + c["tag_sigma_yaw_k"] * rng

    def update_tag(self, fix, rng, t=0.0):
        """fix = (x, y, yaw) of the robot implied by one known-pose tag. Returns True if used."""
        sp, sy = self.tag_sigmas(rng)
        R = np.diag([sp * sp, sp * sp, sy * sy])
        z = np.array(fix, float)
        if not self.initialised:
            self.x, self.P, self.initialised = z.copy(), R, True
            self.last_tag_t = t
            self.accepted += 1
            return True
        y = z - self.x
        y[2] = wrap(y[2])
        S = self.P + R
        m2 = float(y @ np.linalg.solve(S, y))
        if m2 > self.c["gate_chi2"]:
            self.rejected += 1
            return False
        self._update(z, R, np.eye(3), [2])
        self.accepted += 1
        self.last_tag_t = t
        return True

    # ------------------------------------------------------------ outputs
    @property
    def pos_std(self):
        return math.sqrt(max(self.P[0, 0], 0) + max(self.P[1, 1], 0)) if self.initialised else float("inf")

    @property
    def trusted(self):
        return self.initialised and self.pos_std < self.c["trusted_pos_std_m"]

    def inflate(self, pos=0.5, yaw=0.3):
        """Call after a manual takeover: the rover was moved by hand."""
        self.P += np.diag([pos * pos, pos * pos, yaw * yaw])


def tag_fix(obs, marker):
    """Robot world pose (x, y, yaw) implied by seeing a tag whose world pose is known.
    marker = {x, y, normal_yaw}.  obs.normal_heading is the tag normal's heading in the robot frame."""
    yaw = wrap(marker["normal_yaw"] - obs.normal_heading)
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = obs.p_robot
    x = marker["x"] - (c * px - s * py)
    y = marker["y"] - (s * px + c * py)
    return x, y, yaw
