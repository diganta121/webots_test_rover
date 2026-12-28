"""Tag errors that grow towards the picture edge: lens curvature the camera model does not know.

sim.lens_error_k (kinematic simulator, rendered pictures): a point at the picture corner is drawn this share farther from the centre (negative: nearer,
barrel). bend_obs() does the same to one observation, for tests that drive the pose code without pictures."""
import dataclasses
import math

import cv2
import numpy as np


def bend(img, cam, k):
    """The ideal picture -> the picture of a lens with the error k (share of the radius at the corner, growing with the radius squared)."""
    h, w = img.shape[:2]
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    r2 = ((u - cam.cx) ** 2 + (v - cam.cy) ** 2) / (cam.cx ** 2 + cam.cy ** 2)
    f = 1.0 / (1.0 + k * r2)
    return cv2.remap(img, (cam.cx + (u - cam.cx) * f).astype(np.float32), (cam.cy + (v - cam.cy) * f).astype(np.float32), cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE)


def bend_obs(o, cam, k_range=0.3, k_bearing=0.05):
    """A true observation -> what the bent lens reports: distance and direction off by k x (share of the way to the picture edge) squared.
    center_px is set to where the tag stands in the picture, as the detector would."""
    edge = cam.width / (2.0 * cam.fx)
    x = -math.tan(max(-1.4, min(1.4, o.bearing)))
    rho2 = min(abs(x) / edge, 1.0) ** 2
    rng, b = o.range_m * (1.0 + k_range * rho2), o.bearing * (1.0 + k_bearing * rho2)
    return dataclasses.replace(o, p_robot=(rng * math.cos(b), rng * math.sin(b)), range_m=rng, bearing=b, center_px=(cam.cx + cam.fx * x, cam.cy))
