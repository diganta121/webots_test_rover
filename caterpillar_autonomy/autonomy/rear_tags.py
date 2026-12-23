"""May the rear camera's tag sightings be believed? Its position, tilt and field of view are guesses until somebody measures them
(camera_rear.verified). Until then they are compared with where the position says the tag should be, and count only after enough of them agreed."""
import math

import numpy as np

from .mathutil import wrap
from .types import TagObs

N = 20                       # sightings before a decision
BEARING_OK = math.radians(4.0)
RANGE_OK = 0.10


def to_obs(d, t):
    return TagObs(id=int(d["id"]), t=t, p_robot=tuple(d["p_robot"]), normal_heading=d["normal_heading"], range_m=d["range_m"], bearing=d["bearing"],
                  quality=d["quality"], err=d["err"], view_angle=d["view_angle"], size_px=d["size_px"])


class RearTrust:
    def __init__(self, verified):
        self.ok, self.verified, self.d, self.text = bool(verified), bool(verified), [], ""

    def check(self, obs, marker, pose, pose_sure):
        """One sighting against the pose the front camera gave (robot x, y, yaw). Returns True when a decision was just made (see ok, text)."""
        if self.verified or not pose_sure:
            return False
        dx, dy = marker["x"] - pose[0], marker["y"] - pose[1]
        self.d.append((wrap(obs.bearing - math.atan2(dy, dx) + pose[2]), obs.range_m / max(math.hypot(dx, dy), 0.1) - 1.0))
        if len(self.d) < N:
            return False
        b, r = np.median(np.array(self.d), axis=0)
        self.d = []
        was, self.ok = self.ok, bool(abs(b) < BEARING_OK and abs(r) < RANGE_OK)
        txt = (f"rear camera agrees with the front camera (direction {math.degrees(b):+.1f} deg, distance {100 * r:+.0f} %): its tags are used" if self.ok else
               f"rear camera does NOT agree with the front camera: direction {math.degrees(b):+.1f} deg, distance {100 * r:+.0f} %. Not used. "
               f"Direction: camera_rear.yaw_deg minus {math.degrees(b):.1f}; distance: camera_rear.hfov_rad")
        new = was != self.ok or not self.text
        self.text = txt
        return new
