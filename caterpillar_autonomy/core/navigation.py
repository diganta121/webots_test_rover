import math
import time
import numpy as np

class MarkerNavigator:
    """Camera-relative waypoint navigation adapted from the supplied Webots sample."""
    def __init__(self, cfg):
        m, c = cfg['mission'], cfg['control']
        self.ids = [int(m['start_tag_id']), int(m['excavation_tag_id'])]
        if m.get('enable_dump_waypoint', True): self.ids.append(int(m.get('dump_tag_id', 1)))
        self.target_clearance = float(m.get('target_clearance_m', 1.0))
        self.marker_offsets = {int(k): v for k, v in m.get('marker_offsets', {}).items()}
        self.arrive = float(m.get('arrival_tolerance_m', 0.10))
        self.slowdown = float(m.get('slowdown_distance_m', 1.5))
        self.kp = float(c.get('kp_bearing', 1.8))
        self.max_linear = float(c.get('max_linear_fraction', 0.55))
        self.min_linear = float(c.get('min_linear_fraction', 0.12))
        self.max_turn = float(c.get('max_turn_fraction', 0.45))
        self.search_turn = float(c.get('search_turn_fraction', 0.22))
        self.loss_timeout = float(m.get('marker_loss_timeout_s', 1.0))
        self.index = 0
        self.state = 'SEARCH'
        self.last_seen = 0.0
        self.target_x = self.target_z = 0.0
        self.last_tag_id = None
        self.finished = False
        self.hold_at_excavation = bool(cfg.get('mechanism', {}).get('enabled', True))
        self.awaiting_mechanism = False
        self.awaiting_dump = False

    @property
    def active_id(self):
        return self.ids[min(self.index, len(self.ids)-1)]

    def target_from_detection(self, detection):
        # Target is in tag frame, on the tag normal, at configured clearance from tag centre.
        # Tag pose convention follows pupil_apriltags: camera X right, Y down, Z forward.
        tag = detection['tag']
        offset = self.marker_offsets.get(int(tag.tag_id), {})
        d = float(offset.get('distance_m', self.target_clearance))
        a = math.radians(float(offset.get('angle_deg', 0.0)))
        p_tag = np.array([d * math.sin(a), 0.0, d * math.cos(a)], dtype=float)
        p_cam = np.asarray(tag.pose_R, dtype=float) @ p_tag + np.asarray(tag.pose_t, dtype=float).reshape(3)
        return float(p_cam[0]), float(p_cam[2])

    def update(self, detections, manual=False):
        if manual:
            self.state = 'MANUAL'
            return 0.0, 0.0, {'state': self.state, 'active_id': self.active_id}
        if self.state == 'MANUAL': self.state = 'SEARCH'
        if self.awaiting_mechanism:
            self.state = 'EXCAVATION_READY'
            return 0.0, 0.0, self.status(0, 0, 0)
        if self.awaiting_dump:
            self.state = 'DUMP_READY'
            return 0.0, 0.0, self.status(0, 0, 0)
        if self.finished:
            self.state = 'FINISHED'
            return 0.0, 0.0, self.status(0, 0, 0)

        det = detections.get(self.active_id)
        now = time.monotonic()
        if det and det['confirmed']:
            self.target_x, self.target_z = self.target_from_detection(det)
            self.last_seen = now
            self.last_tag_id = self.active_id
            self.state = 'DRIVE'
        elif self.state == 'DRIVE' and now - self.last_seen > self.loss_timeout:
            self.state = 'SEARCH'

        if self.state == 'SEARCH':
            # Slow scan; no blind forward motion.
            left, right = self.search_turn, -self.search_turn
        elif self.state == 'DRIVE':
            dist = math.hypot(self.target_x, self.target_z)
            bearing = math.atan2(self.target_x, max(1e-6, self.target_z))
            if dist <= self.arrive:
                if self.active_id == int(self.ids[1]) and self.hold_at_excavation:
                    self.awaiting_mechanism = True
                    self.state = 'EXCAVATION_READY'
                elif self.active_id == int(self.ids[-1]) and self.hold_at_excavation and len(self.ids) > 2:
                    self.awaiting_dump = True
                    self.state = 'DUMP_READY'
                else:
                    self.index += 1
                    if self.index >= len(self.ids):
                        self.finished = True
                        self.state = 'FINISHED'
                    else:
                        self.state = 'SEARCH'
                left = right = 0.0
            else:
                # Normalized differential drive output. Reduce speed while turning/near target.
                distance_factor = np.clip((dist - self.target_clearance) / max(0.1, self.slowdown-self.target_clearance), 0.0, 1.0)
                speed = self.min_linear + (self.max_linear-self.min_linear) * distance_factor
                speed *= max(0.18, math.cos(bearing))
                turn = float(np.clip(self.kp * bearing, -self.max_turn, self.max_turn))
                left = float(np.clip(speed + turn, -1.0, 1.0))
                right = float(np.clip(speed - turn, -1.0, 1.0))
        else:
            left = right = 0.0
        dist = math.hypot(self.target_x, self.target_z)
        bearing = math.atan2(self.target_x, max(1e-6, self.target_z))
        return left, right, self.status(dist, bearing, det['votes'] if det else 0)

    def release_excavation_waypoint(self):
        """Continue mission after mechanism completion or an explicit skip."""
        if not self.awaiting_mechanism:
            return
        self.awaiting_mechanism = False
        self.awaiting_dump = False
        self.index += 1
        if self.index >= len(self.ids):
            self.finished = True
            self.state = 'FINISHED'
        else:
            self.state = 'SEARCH'
            self.last_seen = 0.0

    def release_dump_waypoint(self):
        if not self.awaiting_dump:
            return
        self.awaiting_dump = False
        self.index += 1
        if self.index >= len(self.ids):
            self.finished = True
            self.state = 'FINISHED'
        else:
            self.state = 'SEARCH'
            self.last_seen = 0.0

    def status(self, dist, bearing, votes):
        return {'state': self.state, 'active_id': self.active_id, 'distance_m': float(dist),
                'bearing_deg': float(math.degrees(bearing)), 'filter_votes': int(votes),
                'finished': self.finished}
