#!/usr/bin/env python3
"""rover_gui: small control panel for the rover (Tkinter, nothing to pip install).

A plain ROS 2 client: it can run on the Jetson or on a laptop on the same network.
It talks only to ROS topics and services (see the table in the package README).

    ros2 run rover_control rover_gui                 # live
    ros2 run rover_control rover_gui --demo          # fake data, no ROS or hardware needed

Drive:   W A S D or arrow keys (hold to move), Q E Z C for arcs, Space = stop, Esc = E-STOP
Arms:    ENABLE SERVOS, then drag a slider (the servo moves when you let go). Angles are in degrees.
"""
import argparse
import math
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np

from rover_control.imaging import image_to_rgb, rgb_to_ppm
from rover_control.logic import ERROR, LEVEL_NAMES, OK, STALE, WARN, level_to_int

SERVO_COUNT = 5
# Same numbers as MIN_DEG / MAX_DEG / HOME_DEG in the ESP32 #2 firmware (and mechanism_bridge defaults).
DEFAULT_SERVO_MIN = '45,16,30,40,0'
DEFAULT_SERVO_MAX = '225,180,260,250,180'
DEFAULT_SERVO_HOME = '154.2,21.5,260,211.1,90'

BG = '#1b1e24'
PANEL = '#252932'
FG = '#e6e8ec'
DIM = '#8d94a3'
GREEN = '#35c26b'
YELLOW = '#e6b422'
RED = '#e5484d'
GREY = '#5b6270'
BLUE = '#4c8dff'
LEVEL_COLOR = {OK: GREEN, WARN: YELLOW, ERROR: RED, STALE: GREY}


def short_message(text, limit=30):
    """Hardware rows are fixed width: shorten the usual wordy messages, then clip."""
    text = re.sub(r' \(/[^)]*\)', '', text)            # drop the "(/topic)" hint
    text = text.replace('never received', 'no data yet')
    for long, short in (('not connected: ', 'NOT CONNECTED: '), (' (sensor scaling NOT calibrated)', ' (uncal.)'),
                        ('connected on /dev/', 'on ')):
        text = text.replace(long, short)
    return text if len(text) <= limit else text[:limit - 1] + '\u2026'


# ======================================================================== backends

class Backend:
    """What the window needs from the outside world."""

    def snapshot(self):
        raise NotImplementedError

    def publish_teleop(self, lin, ang):
        raise NotImplementedError

    def set_estop(self, on):
        raise NotImplementedError

    def servo_enable(self, on):
        raise NotImplementedError

    def servo_send(self, values):
        raise NotImplementedError

    def servo_neutral(self):
        raise NotImplementedError

    def servo_stop(self):
        raise NotImplementedError

    def zero_encoders(self):
        raise NotImplementedError

    def shutdown(self):
        pass


def _quat_to_rpy(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return (math.degrees(math.atan2(sinr, cosr)), math.degrees(math.asin(sinp)),
            math.degrees(math.atan2(siny, cosy)))


class RosBackend(Backend):
    def __init__(self, args):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import BatteryState, Image, Imu, LaserScan
        from std_msgs.msg import Bool, Float32MultiArray, Int32MultiArray, String
        from std_srvs.srv import SetBool, Trigger

        self._rclpy = rclpy
        self._Twist, self._Bool, self._F32 = Twist, Bool, Float32MultiArray
        self._SetBool, self._Trigger = SetBool, Trigger
        rclpy.init(args=args.ros_args)
        self.node = rclpy.create_node('rover_gui')
        n = self.node
        for name, default in (('scan_topic', '/scan'), ('imu_topic', '/imu'),
                              ('rgb_topic', '/camera/camera/color/image_raw'),
                              ('depth_topic', '/camera/camera/depth/image_rect_raw'),
                              ('odom_topic', '/odom')):
            n.declare_parameter(name, default)
        p = lambda name: n.get_parameter(name).value  # noqa: E731

        self._lock = threading.Lock()
        self._s = {'ros_ok': True, 'hw': None, 'ready': None, 'hw_time': 0.0, 'odom': None,
                   'ticks': None, 'rc': None, 'imu': None, 'volts': None, 'amps': None,
                   'servo_state': None, 'servos_enabled': False, 'scan': None,
                   'rgb': None, 'depth': None, 'estop': False, 'source': '-', 'notice': None,
                   'mech_kv': {}, 'drive_kv': {}}
        self._last_img = {'rgb': 0.0, 'depth': 0.0}
        self._img_seq = {'rgb': 0, 'depth': 0}

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_teleop = n.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self._pub_estop = n.create_publisher(Bool, '/estop', latched)
        self._pub_servo = n.create_publisher(Float32MultiArray, '/mech/servo_cmd', 10)
        self._cli_enable = n.create_client(SetBool, '/mech/servo_enable')
        self._cli_neutral = n.create_client(Trigger, '/mech/servo_neutral')
        self._cli_stop = n.create_client(Trigger, '/mech/servo_stop')
        self._cli_zero = n.create_client(Trigger, '/drive/zero_encoders')

        sub = n.create_subscription
        sub(DiagnosticArray, '/hardware/status', self._on_hw, 10)
        sub(Bool, '/hardware/ready', lambda m: self._set('ready', bool(m.data)), 10)
        sub(DiagnosticStatus, '/mech/status', lambda m: self._set('mech_kv', {k.key: k.value for k in m.values}), 10)
        sub(DiagnosticStatus, '/drive/status', lambda m: self._set('drive_kv', {k.key: k.value for k in m.values}), 10)
        sub(Odometry, str(p('odom_topic')), self._on_odom, 10)
        sub(Int32MultiArray, '/drive/encoders', lambda m: self._set('ticks', list(m.data)), 10)
        sub(Int32MultiArray, '/drive/rc', lambda m: self._set('rc', list(m.data)), 10)
        sub(Float32MultiArray, '/mech/current_a', lambda m: self._set('amps', list(m.data)), 10)
        sub(BatteryState, '/mech/battery', lambda m: self._set('volts', float(m.voltage)), 10)
        sub(Float32MultiArray, '/mech/servo_state', lambda m: self._set('servo_state', list(m.data)), 10)
        sub(Bool, '/mech/servos_enabled', lambda m: self._set('servos_enabled', bool(m.data)), latched)
        sub(Bool, '/estop', lambda m: self._set('estop', bool(m.data)), latched)
        sub(String, '/cmd_vel_source', lambda m: self._set('source', m.data), 10)
        sub(Imu, str(p('imu_topic')), self._on_imu, qos_profile_sensor_data)
        sub(LaserScan, str(p('scan_topic')), self._on_scan, qos_profile_sensor_data)
        sub(Image, str(p('rgb_topic')), lambda m: self._on_image('rgb', m), qos_profile_sensor_data)
        sub(Image, str(p('depth_topic')), lambda m: self._on_image('depth', m), qos_profile_sensor_data)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(n)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    # ---- state
    def _set(self, key, value):
        with self._lock:
            self._s[key] = value

    def snapshot(self):
        with self._lock:
            return dict(self._s)

    def _notice(self, text):
        self._set('notice', (time.monotonic(), text))

    # ---- subscriptions
    def _on_hw(self, msg):
        rows = []
        for st in msg.status:
            kv = {k.key: k.value for k in st.values}
            rows.append({'name': st.name, 'level': level_to_int(st.level), 'message': st.message,
                         'required': kv.get('required', 'true') == 'true',
                         'rate': float(kv.get('rate_hz', 0) or 0)})
        with self._lock:
            self._s['hw'] = rows
            self._s['hw_time'] = time.monotonic()

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * q.z * q.z))
        self._set('odom', {'x': m.pose.pose.position.x, 'y': m.pose.pose.position.y, 'yaw': yaw,
                           'v': m.twist.twist.linear.x, 'w': m.twist.twist.angular.z})

    def _on_imu(self, m):
        q = m.orientation
        have_q = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5
        rpy = _quat_to_rpy(q) if have_q else None
        self._set('imu', {'rpy': rpy,
                          'acc': (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z),
                          'gyr': (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)})

    def _on_scan(self, m):
        self._set('scan', (np.asarray(m.ranges, dtype=np.float32), m.angle_min, m.angle_increment, m.range_max))

    def _on_image(self, kind, msg):
        now = time.monotonic()
        if now - self._last_img[kind] < 0.2:        # 5 Hz is plenty for a thumbnail
            return
        self._last_img[kind] = now
        try:
            result = image_to_rgb(msg, max_width=224)
        except Exception:
            return
        if result is None:
            return
        self._img_seq[kind] += 1
        self._set(kind, (result[0], self._img_seq[kind], result[1]))

    # ---- commands
    def publish_teleop(self, lin, ang):
        t = self._Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self._pub_teleop.publish(t)

    def set_estop(self, on):
        self._set('estop', bool(on))
        self._pub_estop.publish(self._Bool(data=bool(on)))

    def servo_send(self, values):
        self._pub_servo.publish(self._F32(data=[float(v) for v in values]))

    def _call(self, client, request, label):
        if not client.service_is_ready():
            self._notice('%s: service not available (is mechanism_bridge running?)' % label)
            return

        def done(future):
            try:
                r = future.result()
                self._notice('%s: %s' % (label, r.message or ('ok' if r.success else 'failed')))
            except Exception as exc:
                self._notice('%s failed: %s' % (label, exc))
        client.call_async(request).add_done_callback(done)

    def servo_enable(self, on):
        req = self._SetBool.Request()
        req.data = bool(on)
        self._call(self._cli_enable, req, 'servo enable' if on else 'servo disable')

    def servo_neutral(self):
        self._call(self._cli_neutral, self._Trigger.Request(), 'servo neutral')

    def servo_stop(self):
        self._call(self._cli_stop, self._Trigger.Request(), 'servo freeze')

    def zero_encoders(self):
        self._call(self._cli_zero, self._Trigger.Request(), 'zero encoders')

    def shutdown(self):
        try:
            self.publish_teleop(0.0, 0.0)
            self._executor.shutdown()
            self.node.destroy_node()
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class DemoBackend(Backend):
    """Fake rover so the window can be tried (and its layout checked) with no ROS and no hardware."""

    def __init__(self, args):
        self.t0 = time.monotonic()
        self.pose = [0.0, 0.0, 0.0]
        self.cmd = (0.0, 0.0, 0.0)          # lin, ang, time received
        self.estop = False
        self.enabled = False
        self.home = [float(v) for v in args.servo_home]
        self.servos = list(self.home)
        self.targets = list(self.home)
        self.notice = None
        self.ticks = [0.0] * 4
        self.last = time.monotonic()
        self.seq = 0
        self.imgs = self._make_images()

    def _make_images(self):
        h, w = 160, 214
        yy, xx = np.mgrid[0:h, 0:w]
        rgb = np.stack([(xx * 255 // w), (yy * 255 // h), np.full((h, w), 120)], axis=-1).astype(np.uint8)
        rgb[66:106, 80:134] = (230, 190, 60)
        depth = (0.6 + 3.0 * (xx / float(w)) + 0.4 * np.sin(yy / 18.0)).astype(np.float32)
        depth[66:106, 80:134] = 1.4
        from rover_control.imaging import colorize_depth
        return rgb, colorize_depth(depth)

    def _advance(self):
        now = time.monotonic()
        dt = now - self.last
        self.last = now
        lin, ang, stamp = self.cmd
        if self.estop or now - stamp > 0.5:
            lin = ang = 0.0
        self.pose[2] += ang * dt
        self.pose[0] += lin * math.cos(self.pose[2]) * dt
        self.pose[1] += lin * math.sin(self.pose[2]) * dt
        for i in range(4):
            self.ticks[i] += lin * 5093.0 * dt * (1 if i % 2 == 0 else 1)
        if self.enabled:
            for i in range(SERVO_COUNT):
                step = 40.0 * dt             # the board's default slew, degrees per second
                self.servos[i] += max(-step, min(step, self.targets[i] - self.servos[i]))
        return lin, ang

    def snapshot(self):
        lin, ang = self._advance()
        t = time.monotonic() - self.t0
        angles = np.deg2rad(np.arange(0, 360, 1.0))
        ranges = 2.6 + 0.2 * np.sin(angles * 3 + t)
        ranges[85:100] = 1.1
        ranges[250:262] = 0.9
        hw = [
            {'name': 'ESP32 #1 Drive', 'level': OK, 'message': 'connected on /dev/ttyUSB0', 'required': True, 'rate': 20.0},
            {'name': 'ESP32 #2 Sensors/Servos', 'level': OK, 'message': 'connected on /dev/ttyUSB1', 'required': True, 'rate': 10.0},
            {'name': 'Wheel encoders', 'level': OK, 'message': 'connected, 20.0 Hz', 'required': True, 'rate': 20.0},
            {'name': 'Battery voltage', 'level': OK, 'message': 'connected, 10.0 Hz', 'required': True, 'rate': 10.0},
            {'name': 'LiDAR', 'level': OK, 'message': 'connected, 10.1 Hz', 'required': True, 'rate': 10.1},
            {'name': 'RealSense colour', 'level': OK, 'message': 'connected, 15.0 Hz', 'required': True, 'rate': 15.0},
            {'name': 'RealSense depth', 'level': ERROR, 'message': 'not connected: no data for 4.2 s', 'required': True, 'rate': 0.0},
            {'name': 'IMU', 'level': WARN, 'message': 'not connected: never received (/imu)', 'required': False, 'rate': 0.0},
        ]
        rgb, depth = self.imgs
        self.seq += 1
        return {
            'ros_ok': True, 'hw': hw, 'ready': False, 'hw_time': time.monotonic(),
            'odom': {'x': self.pose[0], 'y': self.pose[1], 'yaw': math.degrees(self.pose[2]), 'v': lin, 'w': ang},
            'ticks': [int(x) for x in self.ticks], 'rc': [0, 0, 0],
            'imu': {'rpy': (1.2, -0.8, math.degrees(self.pose[2])), 'acc': (0.1, 0.0, 9.8), 'gyr': (0.0, 0.0, ang)},
            'volts': 12.1 + 0.05 * math.sin(t), 'amps': [1.2, 1.1, 2.7, 0.4],
            'servo_state': list(self.servos), 'servos_enabled': self.enabled,
            'scan': (ranges.astype(np.float32), 0.0, math.radians(1.0), 8.0),
            'rgb': (rgb, 1, None), 'depth': (depth, 1, 1.4),
            'estop': self.estop, 'source': 'estop' if self.estop else ('teleop' if lin or ang else 'idle'),
            'notice': self.notice, 'mech_kv': {'arm_state': 'MOVING' if self.enabled else 'LOCKED'}, 'drive_kv': {'rc_receiver': 'no'},
        }

    def publish_teleop(self, lin, ang):
        self.cmd = (lin, ang, time.monotonic())

    def set_estop(self, on):
        self.estop = bool(on)

    def _say(self, text):
        self.notice = (time.monotonic(), text)

    def servo_enable(self, on):
        self.enabled = bool(on)
        if on:
            self.targets = list(self.servos)
        self._say('servo %s: ok (demo)' % ('enable' if on else 'disable'))

    def servo_send(self, values):
        if self.enabled and not self.estop:
            for i, v in enumerate(values):
                if not math.isnan(v):          # NaN = leave this servo where it is
                    self.targets[i] = float(v)

    def servo_neutral(self):
        self.targets = list(self.home)
        self._say('servo home pose: ok (demo)')

    def servo_stop(self):
        self.targets = list(self.servos)
        self._say('servo freeze: ok (demo)')

    def zero_encoders(self):
        self.ticks = [0.0] * 4
        self._say('zero encoders: ok (demo)')


# ======================================================================== window

class RoverWindow:
    def __init__(self, root, backend, opts):
        self.root = root
        self.backend = backend
        self.opts = opts
        self.keys = set()
        self.key_press_time = {}
        self.pad_dir = None
        self.zero_until = 0.0
        self.was_driving = False
        self.hw_rows = []
        self.hw_names = None
        self.image_seq = {'rgb': -1, 'depth': -1}
        self.photos = {}
        self.sliders = []
        self.slider_vars = []
        self.now_labels = []
        self.value_labels = []
        self.last_scan_draw = 0.0

        root.title('Rover control')
        root.configure(bg=BG)
        self._style()
        self._build()
        self._bind_keys()
        root.protocol('WM_DELETE_WINDOW', self.close)
        self._teleop_loop()
        self._ui_loop()

    # ------------------------------------------------------------ construction

    def _style(self):
        s = ttk.Style()
        s.theme_use('clam')
        s.configure('.', background=BG, foreground=FG, fieldbackground=PANEL, bordercolor=PANEL)
        s.configure('TFrame', background=BG)
        s.configure('Panel.TFrame', background=PANEL)
        s.configure('TLabel', background=PANEL, foreground=FG)
        s.configure('Dim.TLabel', background=PANEL, foreground=DIM)
        s.configure('Head.TLabel', background=PANEL, foreground=FG, font=('TkDefaultFont', 11, 'bold'))
        s.configure('TLabelframe', background=PANEL, bordercolor=GREY)
        s.configure('TLabelframe.Label', background=PANEL, foreground=BLUE, font=('TkDefaultFont', 10, 'bold'))
        s.configure('TButton', background='#343a46', foreground=FG, padding=5, borderwidth=0)
        s.map('TButton', background=[('active', '#434a59'), ('disabled', '#2a2e37')],
              foreground=[('disabled', GREY)])
        s.configure('Horizontal.TScale', background=PANEL, troughcolor='#12151a')

    def _panel(self, parent, title):
        frame = ttk.LabelFrame(parent, text=' %s ' % title, padding=8)
        return frame

    def _build(self):
        root = self.root
        root.columnconfigure(0, weight=0)
        root.columnconfigure(1, weight=0)
        root.columnconfigure(2, weight=1)
        root.rowconfigure(1, weight=1)

        # ---- header
        head = tk.Frame(root, bg=BG)
        head.grid(row=0, column=0, columnspan=3, sticky='ew', padx=10, pady=(10, 4))
        tk.Label(head, text='ROVER CONTROL', bg=BG, fg=FG, font=('TkDefaultFont', 15, 'bold')).pack(side='left')
        self.badge = tk.Label(head, text='  NO DATA  ', bg=GREY, fg='white', font=('TkDefaultFont', 11, 'bold'))
        self.badge.pack(side='left', padx=14)
        self.source_label = tk.Label(head, text='command source: -', bg=BG, fg=DIM)
        self.source_label.pack(side='left', padx=6)
        self.btn_reset = tk.Button(head, text='RESET E-STOP', bg='#343a46', fg=FG, relief='flat', padx=10,
                                   command=lambda: self.backend.set_estop(False), takefocus=0)
        self.btn_reset.pack(side='right', padx=(8, 0))
        self.btn_estop = tk.Button(head, text='E-STOP  (Esc)', bg=RED, fg='white', relief='flat',
                                   font=('TkDefaultFont', 12, 'bold'), padx=18, pady=4, takefocus=0,
                                   command=lambda: self.backend.set_estop(True))
        self.btn_estop.pack(side='right')

        # ---- columns
        left = tk.Frame(root, bg=BG)
        mid = tk.Frame(root, bg=BG)
        right = tk.Frame(root, bg=BG)
        left.grid(row=1, column=0, sticky='nsw', padx=(10, 5), pady=5)
        mid.grid(row=1, column=1, sticky='nsw', padx=5, pady=5)
        right.grid(row=1, column=2, sticky='nsew', padx=(5, 10), pady=5)

        self._build_hardware(left)
        self._build_drive(left)
        self._build_arms(mid)
        self._build_power(mid)
        self._build_pose(mid)
        self._build_sensors(right)

        self.status = tk.Label(root, text='', bg=BG, fg=DIM, anchor='w')
        self.status.grid(row=2, column=0, columnspan=3, sticky='ew', padx=12, pady=(0, 8))

    def _build_hardware(self, parent):
        self.hw_frame = self._panel(parent, 'Hardware connections')
        self.hw_frame.pack(fill='x', pady=(0, 8))
        self.hw_inner = tk.Frame(self.hw_frame, bg=PANEL, width=330)
        self.hw_inner.pack(fill='x')
        self.hw_empty = tk.Label(self.hw_inner, bg=PANEL, fg=YELLOW, justify='left', wraplength=320,
                                 text='waiting for /hardware/status ...\n(is hardware_monitor running?)')
        self.hw_empty.pack(anchor='w')

    def _rebuild_hardware_rows(self, rows):
        for r in self.hw_rows:
            r['frame'].destroy()
        self.hw_rows = []
        self.hw_empty.pack_forget()
        for row in rows:
            frame = tk.Frame(self.hw_inner, bg=PANEL)
            frame.pack(fill='x', pady=1)
            dot = tk.Label(frame, text='\u25cf', bg=PANEL, fg=GREY, font=('TkDefaultFont', 13))
            dot.pack(side='left')
            name = tk.Label(frame, text=row['name'] + ('' if row['required'] else ' (opt.)'), bg=PANEL, fg=FG,
                            anchor='w', width=20)
            name.pack(side='left', padx=(4, 0))
            msg = tk.Label(frame, text='', bg=PANEL, fg=DIM, anchor='w', width=26, font=('TkDefaultFont', 8))
            msg.pack(side='left')
            self.hw_rows.append({'frame': frame, 'dot': dot, 'msg': msg, 'name': name})

    def _build_drive(self, parent):
        box = self._panel(parent, 'Drive')
        box.pack(fill='x')
        # Bottom rows are packed first so the long hint text sits under the controls, not beside them.
        self.cmd_label = tk.Label(box, text='', bg=PANEL, fg=DIM)
        self.cmd_label.pack(side='bottom', anchor='w', pady=(4, 0))
        tk.Label(box, bg=PANEL, fg=DIM, font=('TkDefaultFont', 8), justify='left',
                 text='Hold W A S D or arrows to drive.  Q E Z C = arcs\n'
                      'Space = stop     Esc = E-STOP').pack(side='bottom', anchor='w', pady=(6, 0))
        pad = tk.Frame(box, bg=PANEL)
        pad.pack(side='left', padx=(0, 12))
        layout = [('\u2196', 1, 1), ('\u2191', 1, 0), ('\u2197', 1, -1),
                  ('\u2190', 0, 1), ('\u25a0', 0, 0), ('\u2192', 0, -1),
                  ('\u2199', -1, -1), ('\u2193', -1, 0), ('\u2198', -1, 1)]
        for i, (text, lin, ang) in enumerate(layout):
            b = tk.Button(pad, text=text, width=3, height=1, font=('TkDefaultFont', 16), bg='#343a46', fg=FG,
                          activebackground=BLUE, relief='flat', takefocus=0)
            b.grid(row=i // 3, column=i % 3, padx=2, pady=2)
            if lin == 0 and ang == 0:
                b.configure(command=self._stop_now, bg='#5a2d31')
            else:
                b.bind('<ButtonPress-1>', lambda e, d=(lin, ang): self._pad(d))
                b.bind('<ButtonRelease-1>', lambda e: self._pad(None))
        side = tk.Frame(box, bg=PANEL)
        side.pack(side='left', fill='x', expand=True)
        self.lin_var = tk.DoubleVar(value=min(0.2, self.opts.max_linear))
        self.ang_var = tk.DoubleVar(value=min(0.5, self.opts.max_angular))
        tk.Label(side, text='Forward speed (m/s)', bg=PANEL, fg=DIM).pack(anchor='w')
        tk.Scale(side, from_=0.05, to=self.opts.max_linear, resolution=0.05, orient='horizontal',
                 variable=self.lin_var, bg=PANEL, fg=FG, troughcolor='#12151a', highlightthickness=0,
                 length=150, takefocus=0).pack(anchor='w')
        tk.Label(side, text='Turn speed (rad/s)', bg=PANEL, fg=DIM).pack(anchor='w')
        tk.Scale(side, from_=0.1, to=self.opts.max_angular, resolution=0.1, orient='horizontal',
                 variable=self.ang_var, bg=PANEL, fg=FG, troughcolor='#12151a', highlightthickness=0,
                 length=150, takefocus=0).pack(anchor='w')

    def _build_arms(self, parent):
        box = self._panel(parent, 'Arms / servos')
        box.pack(fill='x', pady=(0, 8))
        top = tk.Frame(box, bg=PANEL)
        top.pack(fill='x')
        self.btn_enable = tk.Button(top, text='ENABLE SERVOS', bg='#2d5a3d', fg='white', relief='flat', padx=8,
                                    command=self._toggle_servos, takefocus=0)
        self.btn_enable.pack(side='left')
        self.servo_state_label = tk.Label(top, text='servos OFF', bg=PANEL, fg=DIM)
        self.servo_state_label.pack(side='left', padx=8)
        labels = self.opts.servo_labels
        for i in range(SERVO_COUNT):
            row = tk.Frame(box, bg=PANEL)
            row.pack(fill='x', pady=(6, 0))
            tk.Label(row, text=labels[i], bg=PANEL, fg=FG, width=10, anchor='w').pack(side='left')
            var = tk.IntVar(value=int(self.opts.servo_home[i]))
            scale = tk.Scale(row, from_=int(self.opts.servo_min[i]), to=int(self.opts.servo_max[i]), orient='horizontal',
                             variable=var, showvalue=False, length=140, bg=PANEL, fg=FG, troughcolor='#12151a',
                             highlightthickness=0, state='disabled', takefocus=0)
            scale.pack(side='left')
            scale.bind('<ButtonRelease-1>', lambda e, k=i: self._send_one(k))
            value = tk.Label(row, text='%d\u00b0' % self.opts.servo_home[i], bg=PANEL, fg=FG, width=5)
            value.pack(side='left')
            var.trace_add('write', lambda *_a, k=i: self._refresh_value(k))
            now = tk.Label(row, text='--', bg=PANEL, fg=DIM, width=9, anchor='w')
            now.pack(side='left')
            self.sliders.append(scale)
            self.slider_vars.append(var)
            self.value_labels.append(value)
            self.now_labels.append(now)
        tk.Label(box, text='slider = target (deg),  grey = angle reported by the board', bg=PANEL, fg=DIM,
                 font=('TkDefaultFont', 8)).pack(anchor='w', pady=(4, 0))
        btns = tk.Frame(box, bg=PANEL)
        btns.pack(fill='x', pady=(6, 0))
        for text, cmd in (('Send all', self._send_all), ('Home pose', self.backend.servo_neutral),
                          ('Freeze', self.backend.servo_stop)):
            ttk.Button(btns, text=text, command=cmd, takefocus=0).pack(side='left', padx=(0, 6))

    def _build_power(self, parent):
        box = self._panel(parent, 'Power')
        box.pack(fill='x', pady=(0, 8))
        self.power_label = tk.Label(box, text='', bg=PANEL, fg=FG, justify='left', font=('TkFixedFont', 10))
        self.power_label.pack(anchor='w')

    def _build_pose(self, parent):
        box = self._panel(parent, 'Motion and IMU')
        box.pack(fill='x')
        self.pose_label = tk.Label(box, text='', bg=PANEL, fg=FG, justify='left', font=('TkFixedFont', 10))
        self.pose_label.pack(anchor='w')
        ttk.Button(box, text='Zero encoders', command=self.backend.zero_encoders, takefocus=0).pack(anchor='w', pady=(6, 0))

    def _build_sensors(self, parent):
        box = self._panel(parent, 'LiDAR (forward = up, rings every 1 m)')
        box.pack(fill='x')
        self.canvas = tk.Canvas(box, width=300, height=270, bg='#101319', highlightthickness=0)
        self.canvas.pack()
        cams = self._panel(parent, 'RealSense')
        cams.pack(fill='x', pady=(8, 0))
        row = tk.Frame(cams, bg=PANEL)
        row.pack()
        self.cam_labels = {}
        for kind, title in (('rgb', 'Colour'), ('depth', 'Depth (blue near, red far)')):
            col = tk.Frame(row, bg=PANEL)
            col.pack(side='left', padx=4)
            tk.Label(col, text=title, bg=PANEL, fg=DIM, font=('TkDefaultFont', 8)).pack()
            lab = tk.Label(col, text='no image', bg='#101319', fg=GREY, width=30, height=10)
            lab.pack()
            self.cam_labels[kind] = lab
        self.depth_caption = tk.Label(cams, text='', bg=PANEL, fg=DIM)
        self.depth_caption.pack(anchor='w')

    # ------------------------------------------------------------ keyboard and drive

    def _bind_keys(self):
        r = self.root
        r.bind('<KeyPress>', self._on_key_press)
        r.bind('<KeyRelease>', self._on_key_release)
        r.bind('<FocusOut>', lambda e: self.keys.clear())
        r.bind('<Button-1>', lambda e: r.focus_set(), add='+')
        r.focus_set()

    def _on_key_press(self, event):
        k = event.keysym.lower()
        if k == 'escape':
            self.backend.set_estop(True)
            return
        if k == 'space':
            self._stop_now()
            return
        self.keys.add(k)
        self.key_press_time[k] = time.monotonic()

    def _on_key_release(self, event):
        k = event.keysym.lower()
        released = time.monotonic()
        # X11 auto-repeat sends a release right before each repeated press: only drop the key if
        # no new press shows up in the next few milliseconds.
        self.root.after(60, lambda: self._drop_key(k, released))

    def _drop_key(self, k, released):
        if self.key_press_time.get(k, 0.0) <= released:
            self.keys.discard(k)

    def _pad(self, direction):
        self.pad_dir = direction

    def _stop_now(self):
        self.keys.clear()
        self.pad_dir = None
        self.zero_until = time.monotonic() + 0.6

    def _direction(self):
        k = self.keys
        lin = ang = 0.0
        if 'w' in k or 'up' in k:
            lin += 1
        if 's' in k or 'down' in k:
            lin -= 1
        if 'a' in k or 'left' in k:
            ang += 1
        if 'd' in k or 'right' in k:
            ang -= 1
        for key, (dl, da) in (('q', (1, 1)), ('e', (1, -1)), ('z', (-1, -1)), ('c', (-1, 1))):
            if key in k:
                lin += dl
                ang += da
        if self.pad_dir:
            lin += self.pad_dir[0]
            ang += self.pad_dir[1]
        return max(-1.0, min(1.0, lin)), max(-1.0, min(1.0, ang))

    def _teleop_loop(self):
        now = time.monotonic()
        lin_d, ang_d = self._direction()
        moving = (lin_d != 0.0 or ang_d != 0.0) and not self.backend_estop()
        if moving:
            lin, ang = lin_d * self.lin_var.get(), ang_d * self.ang_var.get()
            self.backend.publish_teleop(lin, ang)
            self.was_driving = True
            self.cmd_label.configure(text='sending: %.2f m/s, %.2f rad/s' % (lin, ang), fg=GREEN)
        elif self.was_driving or now < self.zero_until:
            self.backend.publish_teleop(0.0, 0.0)          # explicit zero, then go quiet
            self.was_driving = False
            self.cmd_label.configure(text='stopped', fg=DIM)
        else:
            self.cmd_label.configure(text='idle (not sending)', fg=DIM)
        self.root.after(50, self._teleop_loop)

    def backend_estop(self):
        return bool(self._snap.get('estop')) if hasattr(self, '_snap') else False

    # ------------------------------------------------------------ servos

    def _refresh_value(self, k):
        self.value_labels[k].configure(text='%d\u00b0' % self.slider_vars[k].get())

    def _toggle_servos(self):
        enabled = bool(self._snap.get('servos_enabled')) if hasattr(self, '_snap') else False
        if enabled:
            self.backend.servo_enable(False)
            return
        if messagebox.askokcancel(
                'Enable servos',
                'Enabling powers every servo. On the first enable after the ESP32 powers up the servos snap to the '
                'firmware HOME pose (%s degrees), because the board writes that pose the moment it attaches.\n\n'
                'Put the arm at that pose first and keep clear of it.\n\nEnable now?'
                % ', '.join('%d' % v for v in self.opts.servo_home)):
            self.backend.servo_enable(True)

    def _servos_usable(self):
        snap = getattr(self, '_snap', {})
        return bool(snap.get('servos_enabled')) and not snap.get('estop')

    def _send_one(self, k):
        if not self._servos_usable():
            return
        values = [float('nan')] * SERVO_COUNT   # NaN = leave the others where they are
        values[k] = self.slider_vars[k].get()
        self.backend.servo_send(values)

    def _send_all(self):
        if not self._servos_usable():
            self.status.configure(text='Enable the servos first (and clear the E-stop).', fg=YELLOW)
            return
        self.backend.servo_send([v.get() for v in self.slider_vars])

    # ------------------------------------------------------------ periodic refresh

    def _ui_loop(self):
        try:
            self._snap = self.backend.snapshot()
            self._refresh(self._snap)
        except Exception as exc:                 # never let a bad message kill the window
            self.status.configure(text='GUI error: %s' % exc, fg=RED)
        self.root.after(100, self._ui_loop)

    def _refresh(self, s):
        now = time.monotonic()
        # ---- header
        estop = bool(s.get('estop'))
        hw = s.get('hw')
        hw_fresh = hw is not None and now - s.get('hw_time', 0.0) < 3.0
        if estop:
            self.badge.configure(text='  E-STOP  ', bg=RED)
        elif not hw_fresh:
            self.badge.configure(text='  NO MONITOR  ', bg=GREY)
        elif s.get('ready'):
            self.badge.configure(text='  READY  ', bg=GREEN)
        else:
            self.badge.configure(text='  NOT READY  ', bg=RED)
        self.source_label.configure(text='command source: %s' % s.get('source', '-'))
        self.btn_estop.configure(relief='sunken' if estop else 'flat')

        # ---- hardware list
        if hw_fresh:
            names = [(r['name'], r['required']) for r in hw]
            if names != self.hw_names:
                self.hw_names = names
                self._rebuild_hardware_rows(hw)
            for widgets, row in zip(self.hw_rows, hw):
                widgets['dot'].configure(fg=LEVEL_COLOR.get(row['level'], GREY))
                widgets['msg'].configure(text=short_message(row['message']),
                                         fg=DIM if row['level'] == OK else LEVEL_COLOR.get(row['level'], DIM))
        elif hw is not None and self.hw_rows:
            for widgets in self.hw_rows:
                widgets['dot'].configure(fg=GREY)
                widgets['msg'].configure(text='hardware_monitor stopped', fg=YELLOW)

        # ---- servos
        enabled = bool(s.get('servos_enabled'))
        self.btn_enable.configure(text='DISABLE SERVOS' if enabled else 'ENABLE SERVOS',
                                  bg='#6b3a2d' if enabled else '#2d5a3d')
        self.servo_state_label.configure(text='servos ON' if enabled else 'servos OFF',
                                         fg=GREEN if enabled else DIM)
        for scale in self.sliders:
            scale.configure(state='normal' if (enabled and not estop) else 'disabled')
        state = s.get('servo_state')
        if enabled and not getattr(self, '_was_enabled', False) and state:
            for var, angle in zip(self.slider_vars, state):       # start the sliders where the arm really is
                var.set(int(round(angle)))
        self._was_enabled = enabled
        for i, lab in enumerate(self.now_labels):
            lab.configure(text=('%.0f\u00b0' % state[i]) if state and i < len(state) and enabled else '--')

        # ---- power / motion
        volts, amps = s.get('volts'), s.get('amps')
        mech = s.get('mech_kv', {})
        lines = ['Battery  %s' % ('%.2f V' % volts if volts is not None else '--')]
        for i, name in enumerate(('Left drive', 'Right drive', 'Total', 'Arm')):
            lines.append('%-11s %s' % (name, '%+.2f A' % amps[i] if amps and i < len(amps) else '--'))
        if mech.get('arm_state'):
            lines.append('Arm state   %s' % mech['arm_state'])
        if mech.get('limits_confirmed') == 'false':
            lines.append('Firmware: LIMITS_NOT_CONFIRMED')
            lines.append('(arm cannot move until flashed)')
        self.power_label.configure(text='\n'.join(lines))

        o, t, rc, imu = s.get('odom'), s.get('ticks'), s.get('rc'), s.get('imu')
        lines = []
        lines.append('x %+6.2f  y %+6.2f  yaw %+6.1f\u00b0' % (o['x'], o['y'], o['yaw']) if o else 'odometry --')
        lines.append('v %+5.2f m/s   w %+5.2f rad/s' % (o['v'], o['w']) if o else '')
        lines.append('ticks FL %s  FR %s' % ((t[0], t[1]) if t else ('--', '--')))
        lines.append('      RL %s  RR %s' % ((t[2], t[3]) if t else ('--', '--')))
        if rc is not None:
            lines.append('RC receiver: %s' % ('OVERRIDE ON' if rc[0] > 1500 else ('linked' if rc[0] > 0 else 'none')))
        if imu:
            if imu['rpy']:
                lines.append('IMU rpy %+6.1f %+6.1f %+6.1f\u00b0' % imu['rpy'])
            lines.append('acc %+5.1f %+5.1f %+5.1f m/s\u00b2' % imu['acc'])
            lines.append('gyr %+5.2f %+5.2f %+5.2f rad/s' % imu['gyr'])
        else:
            lines.append('IMU --')
        self.pose_label.configure(text='\n'.join(lines))

        # ---- lidar and cameras
        if now - self.last_scan_draw > 0.2:
            self.last_scan_draw = now
            self._draw_scan(s.get('scan'))
        self._show_image('rgb', s.get('rgb'))
        self._show_image('depth', s.get('depth'))
        depth = s.get('depth')
        if depth and depth[2]:
            self.depth_caption.configure(text='centre distance: %.2f m' % depth[2])

        # ---- status line
        notice = s.get('notice')
        if notice and now - notice[0] < 8.0:
            self.status.configure(text=notice[1], fg=YELLOW)
        else:
            self.status.configure(text='' if hw_fresh else 'No /hardware/status yet. Start: ros2 launch rover_control rover.launch.py', fg=DIM)

    def _draw_scan(self, scan):
        c = self.canvas
        c.delete('all')
        w, h = int(c['width']), int(c['height'])
        cx, cy = w // 2, h - 30
        scale = (h - 50) / 3.5
        for meters in (1, 2, 3):
            r = meters * scale
            c.create_arc(cx - r, cy - r, cx + r, cy + r, start=0, extent=180, style='arc', outline='#2a303b')
            c.create_text(cx + 4, cy - r - 2, text='%dm' % meters, fill='#4a5262', anchor='sw', font=('TkDefaultFont', 7))
        c.create_polygon(cx - 7, cy + 8, cx + 7, cy + 8, cx, cy - 12, fill=BLUE, outline='')
        if scan is None:
            c.create_text(w // 2, h // 2, text='no /scan', fill=GREY)
            return
        ranges, a0, inc, rmax = scan
        idx = np.arange(0, len(ranges), max(1, len(ranges) // 400))
        r = ranges[idx]
        ok = np.isfinite(r) & (r > 0.05) & (r < min(rmax, 3.5))
        ang = a0 + idx * inc
        xs = cx - (r * np.sin(ang)) * scale
        ys = cy - (r * np.cos(ang)) * scale
        for x, y in zip(xs[ok], ys[ok]):
            c.create_rectangle(x - 1, y - 1, x + 1, y + 1, fill=GREEN, outline='')

    def _show_image(self, kind, item):
        label = self.cam_labels[kind]
        if item is None:
            return
        rgb, seq = item[0], item[1]
        if seq == self.image_seq[kind]:
            return
        self.image_seq[kind] = seq
        try:
            photo = tk.PhotoImage(data=rgb_to_ppm(rgb), format='PPM')
        except tk.TclError:
            return
        self.photos[kind] = photo                      # keep a reference or Tk drops it
        label.configure(image=photo, text='', width=photo.width(), height=photo.height())

    # ------------------------------------------------------------ shutdown

    def close(self):
        try:
            self.backend.publish_teleop(0.0, 0.0)
        finally:
            self.backend.shutdown()
            self.root.destroy()


# ======================================================================== entry point

def parse_args(argv):
    ros_args = []
    if '--ros-args' in argv:
        i = argv.index('--ros-args')
        argv, ros_args = argv[:i], argv[i:]
    ap = argparse.ArgumentParser(description='Small control panel for the rover.')
    ap.add_argument('--demo', action='store_true', help='fake data: no ROS and no hardware needed')
    ap.add_argument('--servo-labels', default='Servo 1,Servo 2,Servo 3,Servo 4,Servo 5',
                    help='comma separated names for the 5 servos')
    ap.add_argument('--servo-min', default=DEFAULT_SERVO_MIN, help='5 comma separated minimum angles, degrees')
    ap.add_argument('--servo-max', default=DEFAULT_SERVO_MAX, help='5 comma separated maximum angles, degrees')
    ap.add_argument('--servo-home', default=DEFAULT_SERVO_HOME, help='5 comma separated start/home angles, degrees')
    ap.add_argument('--max-linear', type=float, default=0.5, help='top of the speed slider, m/s')
    ap.add_argument('--max-angular', type=float, default=1.0, help='top of the turn slider, rad/s')
    args = ap.parse_args(argv[1:])
    labels = [s.strip() for s in args.servo_labels.split(',')]
    labels = (labels + ['Servo %d' % (i + 1) for i in range(SERVO_COUNT)])[:SERVO_COUNT]
    args.servo_labels = labels
    for name in ('servo_min', 'servo_max', 'servo_home'):
        values = [float(v) for v in str(getattr(args, name)).split(',')]
        if len(values) != SERVO_COUNT:
            ap.error('--%s needs %d comma separated values' % (name.replace('_', '-'), SERVO_COUNT))
        setattr(args, name, values)
    args.ros_args = ros_args
    return args


def main(argv=None):
    args = parse_args(list(sys.argv if argv is None else argv))
    backend = DemoBackend(args) if args.demo else RosBackend(args)
    root = tk.Tk()
    RoverWindow(root, backend, args)
    root.mainloop()


if __name__ == '__main__':
    main()
