"""Competition drawing <-> supplied Webots world coordinates.

The uploaded Webots world is Z-up: its floor is in the world X/Y plane.
The transform is configurable so axis swap/sign/rotation corrections stay in one file.
"""
import math
import yaml

class CoordinateTransform:
    def __init__(self, cfg):
        self.ox = float(cfg.get('webots_origin_x', 0.0))
        self.oy = float(cfg.get('webots_origin_y', cfg.get('webots_origin_z', 0.0)))
        self.swap = bool(cfg.get('swap_axes', False))
        self.sx = float(cfg.get('sign_x', 1.0))
        self.sy = float(cfg.get('sign_y', cfg.get('sign_z', -1.0)))
        self.rot = math.radians(float(cfg.get('rotation_deg', 0.0)))

    @classmethod
    def from_yaml(cls, path='config/coordinates.yaml'):
        with open(path, encoding='utf-8') as f:
            return cls(yaml.safe_load(f) or {})

    def competition_to_webots(self, x, y):
        a, b = (y, x) if self.swap else (x, y)
        a *= self.sx
        b *= self.sy
        c, s = math.cos(self.rot), math.sin(self.rot)
        return self.ox + c*a - s*b, self.oy + s*a + c*b

    def webots_to_competition(self, wx, wy):
        a, b = wx-self.ox, wy-self.oy
        c, s = math.cos(self.rot), math.sin(self.rot)
        a, b = c*a+s*b, -s*a+c*b
        a /= self.sx
        b /= self.sy
        return (b, a) if self.swap else (a, b)
