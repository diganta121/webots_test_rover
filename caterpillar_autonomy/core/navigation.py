"""Marker-to-marker navigator with short-term landmark memory and dead-reckoning fallback.

Coordinate convention: robot/camera X=right, Z=forward; positive bearing means target is right.
The landmark map is a temporary local map, not survey-grade localization. Its accuracy depends
on fresh AprilTag poses and odometry quality.
"""
import math
import time
from collections import deque
import numpy as np


class MarkerNavigator:
    def __init__(self, cfg):
        m, c = cfg['mission'], cfg['control']
        # Challenge test sequence requested by user: start -> excavation -> dump.
        self.ids = [int(m.get('start_tag_id', 0)),
                    int(m.get('excavation_tag_id', 1))]
        if m.get('enable_dump_waypoint', True):
            self.ids.append(int(m.get('dump_tag_id', 2)))
        self.target_clearance = float(m.get('target_clearance_m', 1.0))
        self.marker_offsets = {int(k): v for k, v in m.get('marker_offsets', {}).items()}
        self.arrive = float(m.get('arrival_tolerance_m', 0.10))
        self.slowdown = float(m.get('slowdown_distance_m', 1.5))
        self.kp = float(c.get('kp_bearing', 1.2))
        self.max_linear = float(c.get('max_linear_fraction', 0.20))
        self.min_linear = float(c.get('min_linear_fraction', 0.045))
        self.max_turn = float(c.get('max_turn_fraction', 0.18))
        self.search_turn = float(c.get('search_turn_fraction', 0.025))
        self.search_sweep_s = float(m.get('search_sweep_seconds', 28.0))
        self.loss_timeout = float(m.get('marker_loss_timeout_s', 0.30))
        self.close_reverse_range = float(m.get('close_marker_reverse_range_m', 0.72))
        self.backoff_s = float(m.get('close_marker_reverse_seconds', 0.65))
        self.backoff_speed = float(c.get('backoff_fraction', 0.075))
        self.side_bearing_deg = float(m.get('side_marker_bearing_deg', 22.0))
        self.odom_full_scale = float(c.get('odometry_full_scale_mps', 0.42))
        self.track_width = float(c.get('odometry_track_width_m', 0.40))

        self.index = 0
        self.state = 'SEARCH'
        self.search_started = time.monotonic()
        self.search_direction = 1.0
        self.last_seen = 0.0
        self.last_tag_id = None
        self.last_bearing = 0.0
        self.last_center_range = None
        self.range_history = deque(maxlen=6)
        self.backoff_until = 0.0
        self.target_x = self.target_z = 0.0
        self.last_command = (0.0, 0.0)
        self.last_update = time.monotonic()

        # Local odometry pose and a temporary map of observed marker/waypoint positions.
        self.pose_x = self.pose_z = self.pose_yaw = 0.0
        self.odom_source = 'COMMAND_ESTIMATE'
        self.landmark_map = {}
        self.map_enabled = bool(m.get('enable_temporary_map', True))
        self.hold_at_excavation = bool(cfg.get('mechanism', {}).get('enabled', False))
        self.awaiting_mechanism = False
        self.awaiting_dump = False
        self.finished = False

    @property
    def active_id(self):
        return self.ids[min(self.index, len(self.ids) - 1)]

    def _integrate_odometry(self, now, odom_delta=None):
        dt = max(0.0, min(0.25, now - self.last_update))
        self.last_update = now
        if odom_delta is not None:
            # Measured left/right wheel travel in metres (preferred when encoders exist).
            dl, dr = float(odom_delta[0]), float(odom_delta[1])
            ds = 0.5 * (dl + dr)
            self.odom_source = 'ENCODERS'
            dyaw = (dl - dr) / max(0.05, self.track_width)
        else:
            lcmd, rcmd = self.last_command
            vl, vr = lcmd * self.odom_full_scale, rcmd * self.odom_full_scale
            ds = 0.5 * (vl + vr) * dt
            # In this project +X is right and +Z is forward; left wheel faster
            # turns the nose right, so positive map yaw is a right turn.
            dyaw = (vl - vr) / max(0.05, self.track_width) * dt
            self.odom_source = 'COMMAND_ESTIMATE'
        mid = self.pose_yaw + 0.5 * dyaw
        self.pose_x += ds * math.sin(mid)
        self.pose_z += ds * math.cos(mid)
        self.pose_yaw += dyaw

    def _robot_to_world(self, x, z):
        # Local x right, z forward; positive yaw turns the robot toward its right.
        wx = self.pose_x + x * math.cos(self.pose_yaw) + z * math.sin(self.pose_yaw)
        wz = self.pose_z - x * math.sin(self.pose_yaw) + z * math.cos(self.pose_yaw)
        return float(wx), float(wz)

    def _world_to_robot(self, wx, wz):
        dx, dz = wx - self.pose_x, wz - self.pose_z
        x = dx * math.cos(self.pose_yaw) - dz * math.sin(self.pose_yaw)
        z = dx * math.sin(self.pose_yaw) + dz * math.cos(self.pose_yaw)
        return float(x), float(z)

    def _target_from_detection(self, detection):
        tag = detection['tag']
        tid = int(tag.tag_id)
        offset = self.marker_offsets.get(tid, {})
        # distance_m is the requested stand-off waypoint from the marker plane.
        d = float(offset.get('distance_m', self.target_clearance))
        a = math.radians(float(offset.get('angle_deg', 0.0)))
        p_tag = np.array([d * math.sin(a), 0.0, d * math.cos(a)], dtype=float)
        p_cam = np.asarray(tag.pose_R, dtype=float) @ p_tag + np.asarray(tag.pose_t, dtype=float).reshape(3)
        tag_center = np.asarray(tag.pose_t, dtype=float).reshape(3)
        return float(p_cam[0]), float(p_cam[2]), float(tag_center[0]), float(tag_center[2])

    def _remember_marker(self, tid, tx, tz, cx, cz, now):
        if not self.map_enabled:
            return
        tag_world = self._robot_to_world(cx, cz)
        waypoint_world = self._robot_to_world(tx, tz)
        self.landmark_map[int(tid)] = {
            'tag_world_x_m': tag_world[0], 'tag_world_z_m': tag_world[1],
            'waypoint_world_x_m': waypoint_world[0], 'waypoint_world_z_m': waypoint_world[1],
            'observed_at': now, 'range_m': math.hypot(cx, cz),
            'bearing_deg': math.degrees(math.atan2(cx, max(1e-6, cz)))
        }

    def _mapped_target_relative(self, tid):
        item = self.landmark_map.get(int(tid))
        if not item:
            return None
        return self._world_to_robot(item['waypoint_world_x_m'], item['waypoint_world_z_m'])

    def _start_search(self, now):
        self.state = 'SEARCH'
        self.search_started = now
        # Aim search toward the last side on which the marker was seen.
        if abs(self.last_bearing) > math.radians(4):
            self.search_direction = 1.0 if self.last_bearing > 0 else -1.0

    def _advance_waypoint(self, now):
        reached = self.active_id
        self.index += 1
        if self.index >= len(self.ids):
            self.finished = True
            self.state = 'FINISHED'
            return
        self.last_tag_id = reached
        self.range_history.clear()
        self.last_center_range = None
        self._start_search(now)

    def update(self, detections, manual=False, odom_delta=None):
        now = time.monotonic()
        self._integrate_odometry(now, odom_delta)
        if manual:
            self.state = 'MANUAL'
            self.last_command = (0.0, 0.0)
            return 0.0, 0.0, self.status(0, 0, 0)
        if self.state == 'MANUAL':
            self._start_search(now)
        if self.awaiting_mechanism:
            self.state = 'EXCAVATION_READY'
            self.last_command = (0.0, 0.0)
            return 0.0, 0.0, self.status(0, 0, 0)
        if self.awaiting_dump:
            self.state = 'DUMP_READY'
            self.last_command = (0.0, 0.0)
            return 0.0, 0.0, self.status(0, 0, 0)
        if self.finished:
            self.state = 'FINISHED'
            self.last_command = (0.0, 0.0)
            return 0.0, 0.0, self.status(0, 0, 0)

        # Build/update the temporary map from every fresh visible marker, not only
        # the currently selected waypoint. This lets the robot remember later tags.
        for seen_id, seen_det in detections.items():
            if seen_det and seen_det.get('confirmed', True) and seen_det.get('fresh', True):
                try:
                    sx, sz, scx, scz = self._target_from_detection(seen_det)
                    self._remember_marker(int(seen_id), sx, sz, scx, scz, now)
                except (KeyError, TypeError, ValueError):
                    pass

        det = detections.get(self.active_id)
        fresh = bool(det and det.get('confirmed', True) and det.get('fresh', True))
        left = right = 0.0

        if fresh:
            tx, tz, cx, cz = self._target_from_detection(det)
            self.target_x, self.target_z = tx, tz
            self.last_seen = now
            self.last_tag_id = self.active_id
            self.last_bearing = math.atan2(tx, max(1e-6, tz))
            center_range = math.hypot(cx, cz)
            self.last_center_range = center_range
            self.range_history.append((now, center_range))
            self._remember_marker(self.active_id, tx, tz, cx, cz, now)
            self.state = 'DRIVE'
            self.search_started = None
        elif self.state == 'DRIVE' and now - self.last_seen > self.loss_timeout:
            # A marker that was steadily getting larger/closer and then vanished may
            # have passed too close to the camera. Back up gently before reacquiring.
            closing = (len(self.range_history) >= 2 and
                       self.range_history[-1][1] < self.range_history[0][1])
            if (self.last_center_range is not None and
                    self.last_center_range <= self.close_reverse_range and closing):
                self.state = 'BACKOFF'
                self.backoff_until = now + self.backoff_s
                print(f'[NAV][RECOVERY] Tag {self.active_id} disappeared at {self.last_center_range:.2f} m; reversing briefly.')
            else:
                self._start_search(now)

        # When the marker is not visible, use the map only to predict its bearing.
        # Do not blindly drive forward on a stale estimate.
        if not fresh and self.state in ('SEARCH', 'TARGET_NOT_FOUND'):
            mapped = self._mapped_target_relative(self.active_id)
            if mapped:
                self.target_x, self.target_z = mapped
                self.last_bearing = math.atan2(mapped[0], max(1e-6, mapped[1]))
                if abs(self.last_bearing) > math.radians(4):
                    self.search_direction = 1.0 if self.last_bearing > 0 else -1.0

        if self.state == 'BACKOFF':
            if now < self.backoff_until:
                left = right = -self.backoff_speed
            else:
                self._start_search(now)
        elif self.state == 'SEARCH':
            elapsed = now - (self.search_started if self.search_started is not None else now)
            if elapsed >= self.search_sweep_s:
                self.state = 'TARGET_NOT_FOUND'
                print(f'[NAV][STOP] Tag {self.active_id} not found after slow search sweep.')
            else:
                # Slow in-place search. Direction follows the last bearing so the
                # camera turns back toward a marker that drifted out of frame.
                direction = self.search_direction
                left = self.search_turn * direction
                right = -self.search_turn * direction
        elif self.state == 'TARGET_NOT_FOUND':
            left = right = 0.0
        elif self.state == 'DRIVE':
            dist = math.hypot(self.target_x, self.target_z)
            bearing = math.atan2(self.target_x, max(1e-6, self.target_z))
            if dist <= self.arrive:
                left = right = 0.0
                if self.index == 1 and self.hold_at_excavation:
                    self.awaiting_mechanism = True
                    self.state = 'EXCAVATION_READY'
                elif self.index == 2 and self.hold_at_excavation:
                    self.awaiting_dump = True
                    self.state = 'DUMP_READY'
                else:
                    self._advance_waypoint(now)
            else:
                span = max(0.25, self.slowdown - self.arrive)
                speed = self.min_linear + (self.max_linear - self.min_linear) * float(
                    np.clip((dist - self.arrive) / span, 0.0, 1.0))
                # Reduce forward speed as marker moves toward image edge; turn to centre it.
                centering = float(np.clip(self.kp * bearing, -self.max_turn, self.max_turn))
                speed *= max(0.20, math.cos(bearing))
                left = float(np.clip(speed + centering, -0.25, 0.25))
                right = float(np.clip(speed - centering, -0.25, 0.25))
        else:
            left = right = 0.0

        self.last_command = (left, right)
        dist = math.hypot(self.target_x, self.target_z)
        bearing = math.atan2(self.target_x, max(1e-6, self.target_z))
        return left, right, self.status(dist, bearing, det.get('votes', 0) if fresh else 0)

    def retry_search(self):
        if self.state == 'TARGET_NOT_FOUND':
            self.search_direction *= -1.0
            self._start_search(time.monotonic())

    def release_excavation_waypoint(self):
        if self.awaiting_mechanism:
            self.awaiting_mechanism = False
            self._advance_waypoint(time.monotonic())

    def release_dump_waypoint(self):
        if self.awaiting_dump:
            self.awaiting_dump = False
            self._advance_waypoint(time.monotonic())

    def status(self, dist, bearing, votes):
        return {'state': self.state, 'active_id': self.active_id,
                'sequence': list(self.ids), 'waypoint_index': self.index,
                'distance_m': float(dist), 'bearing_deg': float(math.degrees(bearing)),
                'filter_votes': int(votes), 'finished': self.finished,
                'robot_pose_estimate': {'x_m': self.pose_x, 'z_m': self.pose_z,
                                        'yaw_deg': math.degrees(self.pose_yaw),
                                        'odometry_source': self.odom_source},
                'landmark_map': {str(k): dict(v) for k, v in self.landmark_map.items()},
                'last_marker_range_m': self.last_center_range,
                'search_elapsed_s': round(time.monotonic() - self.search_started, 2) if self.search_started else 0.0}
