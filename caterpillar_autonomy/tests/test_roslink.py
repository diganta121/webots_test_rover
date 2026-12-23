"""The ROS link without ROS: codecs, the motor gate, the RosIO adapter, and a whole mission through the real sockets
(hardware host with the simulator <-> virtual nodes <-> App with RosIO)."""
import math
import struct
import threading
import time
import unittest

import numpy as np

from autonomy.config import load_config
from autonomy.linkgate import MotorGate
from autonomy.roslink import (Endpoint, dict_to_drive, drive_to_dict, link_config, map_to_odom, pack_depth, pack_imu, pack_scan,
                              to_world, unpack_depth, unpack_detections, unpack_imu, unpack_scan)
from autonomy.telemetry import parse_body
from autonomy.types import DepthFrame, DriveCommand, ImuSample, LidarScan, SensorFrame
from adapters.ros_io import RosIO


def body(frame_bytes):
    (n,) = struct.unpack(">I", frame_bytes[:4])
    return parse_body(frame_bytes[4:4 + n])


class CodecTests(unittest.TestCase):
    def test_imu_roundtrip_keeps_missing_fields_missing(self):
        s = ImuSample(t=12.5, q=(1.0, 0.0, 0.1, 0.2), gyro=(0.1, -0.2, 0.3), acc=None, lin=(0.0, 0.0, 0.1), cal=(2, 3, 1, 0), ts_us=123456)
        r = unpack_imu(pack_imu(s))
        self.assertEqual((r.t, r.q, r.gyro, r.acc, r.lin, r.cal, r.ts_us), (s.t, s.q, s.gyro, None, s.lin, s.cal, s.ts_us))

    def test_scan_roundtrip(self):
        s = LidarScan(t=3.0, xy=np.array([[1.0, 2.0], [-0.5, 0.25]]), n_raw=9, frac=np.array([0.0, 1.0]), t0=2.9)
        r = unpack_scan(*body(pack_scan(s)))
        np.testing.assert_allclose(r.xy, s.xy, atol=1e-6)
        np.testing.assert_allclose(r.frac, s.frac)
        self.assertEqual((r.t, r.n_raw, r.t0), (3.0, 9, 2.9))

    def test_depth_roundtrip_in_millimetres_with_stride(self):
        z = np.full((8, 12), 1.2345, np.float32)
        z[0, 0] = np.nan
        d = DepthFrame(t=1.0, depth=z, fx=400.0, fy=400.0, cx=6.0, cy=4.0)
        r, gray = unpack_depth(*body(pack_depth(d, stride=2)))
        self.assertEqual(r.depth.shape, (4, 6))
        self.assertEqual(r.depth[0, 0], 0.0)
        self.assertAlmostEqual(float(r.depth[1, 1]), 1.2345, delta=0.001)
        self.assertEqual((r.fx, r.cx), (200.0, 3.0))
        self.assertIsNone(gray)

    def test_drive_roundtrip_and_garbage_is_zero(self):
        c = DriveCommand(v=0.1, w=-0.4, retrace=True, pivot_clear=True, pwm_override=90, reason="x")
        d = drive_to_dict(c, estop=False, t=2.0)
        r = dict_to_drive(d)
        self.assertEqual((r.v, r.w, r.retrace, r.pivot_clear, r.pwm_override), (0.1, -0.4, True, True, 90))
        bad = dict_to_drive(dict(v=float("nan"), w="fast"))
        self.assertEqual((bad.v, bad.w), (0.0, 0.0))

    def test_map_to_odom_composes_back_to_the_filter_pose(self):
        mb, ob = (3.0, 2.0, 1.2), (-1.0, 0.5, -0.4)
        mo = map_to_odom(mb, ob)
        p = to_world(mo, [ob[:2]])[0]
        np.testing.assert_allclose(p, mb[:2], atol=1e-9)
        self.assertAlmostEqual(mo[2] + ob[2], mb[2])


class GateTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", stage=6)
        self.lc = link_config(self.cfg)
        self.gate = MotorGate(self.cfg, self.lc, clock="wall")

    def frame(self, t=1.0, **kw):
        return SensorFrame(t=t, **kw)

    def clear_scan(self, t=1.0):
        a = np.linspace(-math.pi, math.pi, 90)
        self.gate.set_scan(LidarScan(t=t, xy=np.c_[3 * np.cos(a), 3 * np.sin(a)], n_raw=90))

    def test_no_command_is_zero(self):
        out = self.gate.filter(self.frame(), 0.0, 0.02)
        self.assertEqual((out.v, out.w, out.reason), (0.0, 0.0, "no command"))

    def test_fresh_command_passes_and_times_out(self):
        self.clear_scan()
        self.gate.on_drive(DriveCommand(v=0.1), False, wall=10.0, t=1.0)
        self.assertAlmostEqual(self.gate.filter(self.frame(), 10.05, 0.02).v, 0.1)
        out = self.gate.filter(self.frame(), 10.0 + self.lc["cmd_timeout_s"] + 0.01, 0.02)
        self.assertEqual((out.v, out.reason), (0.0, "command timeout"))

    def test_source_clock_ignores_wall_time(self):
        gate = MotorGate(self.cfg, self.lc, clock="source")
        a = np.linspace(-math.pi, math.pi, 90)
        gate.set_scan(LidarScan(t=1.0, xy=np.c_[3 * np.cos(a), 3 * np.sin(a)], n_raw=90))
        gate.on_drive(DriveCommand(v=0.1), False, wall=0.0, t=1.0)
        self.assertAlmostEqual(gate.filter(self.frame(t=1.1), 99.0, 0.02).v, 0.1)
        self.assertEqual(gate.filter(self.frame(t=1.5), 99.0, 0.02).v, 0.0)

    def test_estop_manual_link_and_drop(self):
        self.clear_scan()
        for kw, est in ((dict(manual=True), False), (dict(link_ok=False), False), (dict(estop=True), False), ({}, True)):
            self.gate.on_drive(DriveCommand(v=0.1), est, wall=0.0, t=1.0)
            self.assertEqual(self.gate.filter(self.frame(**kw), 0.01, 0.02).v, 0.0, (kw, est))
        self.gate.on_drive(DriveCommand(v=0.1), False, wall=0.0, t=1.0)
        self.gate.drop()
        self.assertEqual(self.gate.filter(self.frame(), 0.01, 0.02).v, 0.0)

    def test_local_estop_latches_over_commands(self):
        self.clear_scan()
        self.gate.estop_local = True
        self.gate.on_drive(DriveCommand(v=0.1), False, wall=0.0, t=1.0)
        self.assertEqual(self.gate.filter(self.frame(), 0.0, 0.02).v, 0.0)

    def test_obstacle_just_ahead_slows_or_stops(self):
        x = max(self.cfg["lidar"]["x_m"] + self.cfg["lidar"]["min_range_m"] + 0.01,  # nearest point the range gate keeps, but outside the rover's own body
                self.cfg["robot"]["length_m"] / 2.0 + 0.02)
        ys = np.linspace(-0.05, 0.05, 8)
        self.gate.set_scan(LidarScan(t=1.0, xy=np.c_[np.full(8, x), ys], n_raw=8))
        self.gate.on_drive(DriveCommand(v=0.3), False, wall=0.0, t=1.0)
        out = self.gate.filter(self.frame(), 0.0, 0.02)
        self.assertLess(out.v, 0.2)
        self.assertIn(self.gate.status["limit"], ("speed reduced for clearance", "obstacle ahead"))


class RosIOTests(unittest.TestCase):
    def make(self):
        self.now = [100.0]
        self.sent = []
        cfg = load_config(profile="webots", stage=6)
        return RosIO(cfg, lambda c, e: self.sent.append((c, e)), wall=lambda: self.now[0])

    def state(self, **kw):
        return dict(dict(manual=False, link_ok=True, estop=False, imu_ok=True, imu_yaw=0.5, wheels=[1, 1, 1, 1], wheel_pos=[1, 1]), **kw)

    def test_data_is_attached_once(self):
        io = self.make()
        io.on_scan(LidarScan(t=1.0, xy=np.zeros((1, 2))))
        io.on_image(1.0, np.zeros((20, 20), np.uint8))
        io.on_state(1.0, self.state())
        self.assertTrue(io.wait(0))
        f = io.read_frame()
        self.assertTrue(f.lidar_new and f.image_new and f.link_ok)
        io.on_state(1.02, self.state())
        f = io.read_frame()
        self.assertFalse(f.lidar_new or f.image_new)
        self.assertEqual(f.t, 1.02)

    def test_stale_state_means_link_lost_and_time_goes_on(self):
        io = self.make()
        io.on_state(5.0, self.state())
        io.read_frame()
        self.now[0] += 2.0
        f = io.read_frame()
        self.assertFalse(f.link_ok)
        self.assertGreater(f.t, 6.9)
        self.assertIsNone(f.wheels)
        self.assertTrue(any("ROS link" in p for p in io.health()["problems"]))

    def test_encoder_data_reaches_the_brain_and_is_dropped_when_stale(self):
        """Wheel angles (rad) and the encoder health in aux come from the host through the state, unchanged."""
        io = self.make()
        enc = dict(state="ok", n=12)
        io.on_state(5.0, self.state(wheels=[1.0, 2.0, 3.0, 4.0], wheel_pos=[0.5, 0.6], aux=dict(enc=enc)))
        f = io.read_frame()
        self.assertEqual(f.wheels, (1.0, 2.0, 3.0, 4.0))
        self.assertEqual(f.wheel_pos, (0.5, 0.6))
        self.assertEqual(f.aux["enc"]["state"], "ok")
        self.now[0] += 2.0                                   # the host went quiet: old counts must not be used
        f = io.read_frame()
        self.assertIsNone(f.wheels)
        self.assertIsNone(f.wheel_pos)

    def test_imu_batch_collects_every_sample(self):
        io = self.make()
        for i in range(5):
            io.on_imu(ImuSample(t=i * 0.01, q=(1, 0, 0, 0)))
        io.on_state(0.05, self.state())
        f = io.read_frame()
        self.assertEqual(len(f.imu_batch), 5)
        self.assertEqual(f.imu.t, 0.04)

    def test_a_silent_sensor_stream_stops_the_rover(self):
        io = self.make()
        io.on_imu(ImuSample(t=1.0, q=(1, 0, 0, 0)))
        io.on_scan(LidarScan(t=1.0, xy=np.zeros((1, 2))))
        io.on_state(1.1, self.state())
        self.assertTrue(io.read_frame().link_ok)
        io.on_state(2.0, self.state())                       # the state keeps coming, the IMU and LiDAR nodes are gone
        self.assertFalse(io.read_frame().link_ok)
        self.assertEqual(sorted(io.silent), ["imu", "lidar"])
        self.assertTrue(any("lidar stream stopped" in p for p in io.health()["problems"]))

    def test_emergency_stop_publishes_estop(self):
        io = self.make()
        io.emergency_stop()
        cmd, estop = self.sent[-1]
        self.assertTrue(estop)
        self.assertEqual((cmd.v, cmd.w), (0.0, 0.0))


class RosDashboardTests(unittest.TestCase):
    def test_real_rover_memory_is_the_normal_data_folder_and_sim_is_separate(self):
        from autonomy.ros_profile import ros_overrides
        self.assertNotIn("memory", ros_overrides("hw"))
        self.assertEqual(ros_overrides("sim")["memory"]["dir"], "data_ros/sim")

    def test_motion_and_reconnect_requests_are_refused_passive_ones_are_not(self):
        from autonomy.ros_profile import dashboard_refusal
        from autonomy.selftest import META
        refused = [("/api/cmd", dict(name="connect")), ("/api/pattern", dict(action="start")), ("/api/tune", dict(action="run")),
                   ("/api/selftest", dict(action="full")), ("/api/selftest", dict(action="run")),
                   ("/api/selftest", dict(action="run", step="motors")), ("/api/selftest", dict(action="run", step="turn_cal")),
                   ("/api/selftest", dict(action="run", step="imu_cal"))]
        for path, body in refused:
            self.assertIsNotNone(dashboard_refusal(path, body, META), (path, body))
        allowed = [("/api/cmd", dict(name="estop")), ("/api/cmd", dict(name="stop")), ("/api/param", dict(path="x", value=1)),
                   ("/api/selftest", dict(action="quick")), ("/api/selftest", dict(action="run", step="depth_floor")),
                   ("/api/selftest", dict(action="run", step="cam_focal")), ("/api/selftest", dict(action="save")),
                   ("/api/pattern", dict(action="cancel"))]
        for path, body in allowed:
            self.assertIsNone(dashboard_refusal(path, body, META), (path, body))

    def test_the_dashboard_honours_the_refusal(self):
        from autonomy.dashboard import api_post
        events = []

        class Core:
            def _event(self, *a, **k):
                events.append(a)

        class App:
            core = Core()

            def dashboard_refuses(self, path, body):
                return "no"

            def command(self, *a):
                raise AssertionError("a refused request must not run")
        code, out = api_post(App(), "/api/cmd", dict(name="connect"))
        self.assertEqual((code, out["ok"], out["error"]), (200, False, "no"))
        self.assertTrue(events)


class PeerTests(unittest.TestCase):
    def test_endpoint_stop_gives_up_on_a_stuck_callback(self):
        """A publisher callback that never returns must not hang shutdown: stop() times out and logs it."""
        from autonomy.roslink import Peer
        from autonomy.telemetry import pack_json
        started, release, logs = threading.Event(), threading.Event(), []

        def on_frame(_h, _p):
            started.set()
            release.wait(5.0)

        ep = Endpoint(0, on_frame, bind="127.0.0.1", log=logs.append, join_timeout_s=0.2).start()
        peer = Peer("127.0.0.1", ep.port, dict(source="sim"), reconnect_s=0.05).start()
        try:
            t0 = time.time()
            while not (peer.connected and ep.connected) and time.time() - t0 < 3:
                time.sleep(0.01)
            peer.push("state", pack_json(dict(ch="state")))
            self.assertTrue(started.wait(1.0))
            t1 = time.time()
            ep.stop()
            self.assertLess(time.time() - t1, 1.5)
            self.assertTrue(any("still running" in m for m in logs), logs)
        finally:
            release.set()
            peer.stop()

    def test_endpoint_stop_waits_for_socket_threads(self):
        from autonomy.roslink import Peer
        from autonomy.telemetry import pack_json
        callback_started, release_callback, stop_finished = threading.Event(), threading.Event(), threading.Event()

        def on_frame(_h, _p):
            callback_started.set()
            release_callback.wait(2.0)

        ep = Endpoint(0, on_frame, bind="127.0.0.1").start()
        peer = Peer("127.0.0.1", ep.port, dict(source="sim"), reconnect_s=0.05).start()
        stopper = None
        try:
            t0 = time.time()
            while not (peer.connected and ep.connected) and time.time() - t0 < 3:
                time.sleep(0.01)
            self.assertTrue(ep.connected)
            peer.push("state", pack_json(dict(ch="state")))
            self.assertTrue(callback_started.wait(1.0))
            stopper = threading.Thread(target=lambda: (ep.stop(), stop_finished.set()))
            stopper.start()
            self.assertFalse(stop_finished.wait(0.05), "stop returned while a ROS publisher callback could still be running")
            release_callback.set()
            self.assertTrue(stop_finished.wait(1.0))
            stopper.join()
            self.assertFalse(ep._accept_thread.is_alive())
            self.assertFalse(any(t.is_alive() for t in ep._readers))
        finally:
            release_callback.set()
            if stopper is not None:
                stopper.join(timeout=1.0)
            peer.stop()
            ep.stop()

    def test_a_frame_that_cannot_be_encoded_does_not_end_the_sender(self):
        from autonomy.roslink import Peer
        from autonomy.telemetry import pack_json
        got = []
        ep = Endpoint(0, lambda h, p: got.append(h.get("n")), bind="127.0.0.1").start()
        peer = Peer("127.0.0.1", ep.port, dict(source="sim"), reconnect_s=0.05).start()
        try:
            t0 = time.time()
            while not (peer.connected and ep.connected) and time.time() - t0 < 3:
                time.sleep(0.01)

            def boom():
                raise RuntimeError("bad image")
            peer.push("image", boom)
            peer.push("image", pack_json(dict(ch="x", n=7)))
            t0 = time.time()
            while 7 not in got and time.time() - t0 < 3:
                time.sleep(0.01)
            self.assertIn(7, got)
            self.assertEqual(peer.errors, 1)
        finally:
            peer.stop()
            ep.stop()


class VirtualNodes:
    """What base/lidar/imu/camera nodes do, without ROS: Endpoints that feed a RosIO and send its drive commands back."""

    def __init__(self, rosio, ports):
        self.io = rosio
        self.eps = {r: Endpoint(0, self.on_frame, bind="127.0.0.1").start() for r in ports}

    def ports(self):
        return {r: e.port for r, e in self.eps.items()}

    def on_frame(self, h, payload):
        io, ch = self.io, h["ch"]
        if ch == "state":
            io.on_state(h["t"], h)
        elif ch == "scan":
            io.on_scan(unpack_scan(h, payload))
        elif ch == "imu":
            for a in h["s"]:
                io.on_imu(unpack_imu(a))
        elif ch == "image":
            import cv2
            img = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_UNCHANGED)
            io.on_image(h["t"], img, h.get("intr"), None if h.get("detect") is None else unpack_detections(h["detect"]))
        elif ch == "depth":
            io.on_depth(*unpack_depth(h, payload))

    def send(self, cmd, estop):
        self.eps["base"].send(drive_to_dict(cmd, estop))

    def close(self):
        for e in self.eps.values():
            e.stop()


class LockStep:
    """Server step -> wait for the state -> brain tick -> wait for the drive command: the loop of the ROS stack, deterministic."""

    def __init__(self, test_overrides_, seed=0, start=None):
        from autonomy.app import App
        from autonomy.ioserver import IoServer
        from autonomy.sim.kinsim import SimIO
        cfg = load_config(profile="webots", stage=6, overrides=test_overrides_)
        self.sim = SimIO(cfg, seed=seed, start=start)
        self.nodes = None
        io = RosIO(cfg, lambda c, e: self.nodes.send(c, e), estop_state=lambda: self.app.core.estop, state_timeout_s=60.0)
        self.nodes = VirtualNodes(io, ("base", "lidar", "imu", "camera"))
        scfg = load_config(profile="webots", stage=6, overrides=dict(test_overrides_, ros={"link": {"ports": self.nodes.ports(), "cmd_timeout_s": 0.3,
                                                                                                     "reconnect_s": 0.05, "camera_hz": 100, "depth_hz": 100}}))
        self.server = IoServer(self.sim, scfg, "sim", "webots", 6, clock="source", host="127.0.0.1", log=lambda m: None).start()
        self.app = App(cfg, io, profile="webots", log_dir=None, overrides=test_overrides_)
        self.io = io
        t0 = time.time()
        while not all(self.server.connected().values()):
            if time.time() - t0 > 5:
                raise RuntimeError(f"link not up: {self.server.connected()}")
            time.sleep(0.01)

    def step(self, dt=0.05):
        self.sim.advance(dt)
        want = self.server.counts["state"] + 1
        self.server.step()
        t = self.server._t_prev
        t0 = time.time()
        while not (self.io.state and self.io.state["t"] >= t - 1e-9):
            if time.time() - t0 > 2:
                raise RuntimeError("state did not arrive")
            time.sleep(0.0005)
        self._settle()
        n = self.server.counts["drive"]
        self.app.tick()
        t0 = time.time()
        while self.server.counts["drive"] <= n:
            if time.time() - t0 > 2:
                raise RuntimeError("drive command did not arrive")
            time.sleep(0.0005)
        return want

    def _settle(self):
        """Scan / image of the same step travel on their own sockets: wait for them so the run is repeatable."""
        t = self.server._t_prev
        t0 = time.time()
        while time.time() - t0 < 0.05:
            scan_ok = self.server.counts["scan"] == 0 or (self.io._scan is not None and self.io._scan.t >= self.sim._next_lidar - self.sim.lidar_dt - 1e-6)
            img_ok = self.io._image is None or self.io._image[0] >= self.sim._next_cam - self.sim.cam_dt - 1e-6 or self.io._image[0] >= t - 0.2
            if scan_ok and img_ok:
                return
            time.sleep(0.0005)

    def close(self):
        self.server.close()
        self.nodes.close()
        self.app.core.close()
        self.app.logger.close()


class HostCycleTests(unittest.TestCase):
    """The host loop must not wait for io.health() (it may ask every device) and must report where a cycle's time went."""

    def _server(self, health):
        from autonomy.ioserver import IoServer
        from autonomy.sim.kinsim import SimIO
        from tests.harness import test_overrides
        cfg = load_config(profile="webots", stage=6, overrides=test_overrides(None))
        sim = SimIO(cfg, seed=0)
        sim.health = health
        return sim, IoServer(sim, cfg, "sim", "webots", 6, clock="source", host="127.0.0.1", log=lambda m: None)

    def test_slow_health_does_not_hold_the_cycle_and_the_first_state_has_it(self):
        calls = []
        gate = threading.Event()

        def health():
            calls.append(1)
            if len(calls) > 1:
                gate.wait(5)                          # every refresh after the first one is slow
            return dict(problems=[], n=len(calls))

        sim, srv = self._server(health)
        try:
            sim.advance(0.05)
            f = sim.read_frame()
            self.assertEqual(srv._state(f)["health"]["n"], 1)      # first one: synchronous
            f.t += 1.0
            t0 = time.monotonic()
            st = srv._state(f)                                        # starts the slow refresh, does not wait for it
            self.assertLess(time.monotonic() - t0, 0.5)
            self.assertEqual(st["health"]["n"], 1)                    # the cached answer
            f.t += 1.0
            srv._state(f)
            self.assertEqual(len(calls), 2)                           # no second refresh while one runs
        finally:
            gate.set()

    def test_step_records_where_the_time_went(self):
        sim, srv = self._server(lambda: dict(problems=[]))
        sim.advance(0.05)
        srv.step()
        self.assertEqual(set(srv.timing), {"read", "gate_apply", "publish"})
        self.assertTrue(all(v >= 0.0 for v in srv.timing.values()))


class EndToEndTests(unittest.TestCase):
    def test_nothing_moves_before_start_and_a_silent_brain_stops_the_rover(self):
        from tests.harness import front_of_cfg, test_overrides
        start = front_of_cfg(0, 2.0)
        ls = LockStep(test_overrides(start), start=start)
        try:
            for _ in range(20):
                ls.step()
            self.assertEqual((ls.sim.last_cmd.v, ls.sim.last_cmd.w), (0.0, 0.0))
            ls.app.command("drive", dict(v=0.1, w=0.0, sec=3.0))
            for _ in range(20):
                ls.step()
            self.assertGreater(ls.sim.last_cmd.v, 0.05)
            for _ in range(10):                      # the brain stops ticking: the server keeps stepping
                ls.sim.advance(0.05)
                ls.server.step()
            self.assertEqual((ls.sim.last_cmd.v, ls.sim.last_cmd.w), (0.0, 0.0))
            self.assertEqual(ls.server.gate.status["limit"], "command timeout")
        finally:
            ls.close()

    def test_a_dead_sensor_node_stops_at_once_and_holds(self):
        from tests.harness import front_of_cfg, test_overrides
        start = front_of_cfg(0, 2.0)
        ls = LockStep(test_overrides(start), start=start)
        try:
            ls.step()
            ls.app.command("drive", dict(v=0.1, w=0.0, sec=3.0))
            for _ in range(10):
                ls.step()
            self.assertGreater(ls.sim.last_cmd.v, 0.05)
            ls.nodes.eps["imu"].stop()                      # the imu node dies: its socket closes
            t0 = time.time()
            while "imu" not in ls.server.gate.lost and time.time() - t0 < 2.0:
                time.sleep(0.005)
            self.assertIn("imu", ls.server.gate.lost)
            self.assertEqual(ls.sim.last_cmd.v, 0.0)        # stopped without another server step
            for _ in range(5):
                ls.step()
            self.assertEqual(ls.sim.last_cmd.v, 0.0)        # and held although drive commands keep coming
            self.assertIn("sensor node lost", ls.server.gate.status["limit"])
        finally:
            ls.close()

    def test_estop_through_the_link(self):
        from tests.harness import front_of_cfg, test_overrides
        start = front_of_cfg(0, 2.0)
        ls = LockStep(test_overrides(start), start=start)
        try:
            ls.step()
            ls.app.command("drive", dict(v=0.1, w=0.0, sec=3.0))
            for _ in range(10):
                ls.step()
            ls.app.command("estop")
            ls.step()
            ls.step()
            self.assertEqual((ls.sim.last_cmd.v, ls.sim.last_cmd.w), (0.0, 0.0))
            self.assertEqual(ls.server.gate.status["limit"], "estop")
        finally:
            ls.close()

    def test_mission_completes_through_the_link(self):
        from tests.harness import front_of_cfg, test_overrides
        start = front_of_cfg(0, 2.5, off=0.3)
        ov = test_overrides(start)
        ov["mission"] = {"plan": [{"kind": "goto", "target": 0}]}
        ls = LockStep(ov, start=start)
        try:
            ls.step()
            ls.app.command("start")
            state = None
            for _ in range(2400):                    # 120 s of simulated time
                ls.step()
                state = ls.app.core.mission.state
                if state in ("DONE", "FAULT"):
                    break
            self.assertEqual(state, "DONE", ls.app.core.mission.reason)
        finally:
            ls.close()


if __name__ == "__main__":
    unittest.main()
