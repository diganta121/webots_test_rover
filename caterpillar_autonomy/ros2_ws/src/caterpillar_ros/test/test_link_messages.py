"""What must cross from the hardware host to the brain when they are split over ROS, one test per message, through the real code of both
sides: IoServer -> JSON -> base_node / imu_node conversion -> ROS message -> brain_node's subscriber -> RosIO -> SensorFrame.
The host runs on its own clock like the real rover (source time = time.monotonic(), ROS time = that + epoch_offset): in the simulators the
offset is 0 and a time that is not converted goes unnoticed. The last class does it with live nodes on ROS domain 77 of this machine only."""
import json
import math
import os
import socket
import time
import types

import numpy as np
import pytest

from caterpillar_interfaces.msg import ImuRaw
from caterpillar_ros import base_node, brain_node, common, imu_node

pytestmark = pytest.mark.skipif(not os.environ.get("CATERPILLAR_STACK"), reason="CATERPILLAR_STACK not set: the stack's classes are not importable")

OFFSET = 1.79e9                 # epoch_offset of a real rover: unix time minus time.monotonic()
T = 5000.0                      # the host's clock
DOMAIN = 77
SIGHTING = dict(id=1, p_robot=[-2.5, 0.1], normal_heading=0.02, range_m=2.5, bearing=3.1, quality=0.9, err=0.2, view_angle=0.05, size_px=60.0)


def hw_cfg(tmp_path, **over):
    common.stack_dir()
    from autonomy.config import deep_merge, load_config
    from autonomy.ros_profile import ros_overrides
    ov = deep_merge(ros_overrides("hw"), {"memory": {"dir": str(tmp_path), "autosave": False, "load_map": False, "use_saved_layout": False}})
    ov = deep_merge(ov, over)
    return load_config(profile="hardware", stage=6, overrides=ov), ov


class FakeRover:
    """The hardware adapter's side of the contract: read_frame, apply, emergency_stop, health."""

    def __init__(self):
        from autonomy.types import ArmFeedback, ImuSample, MechStatus, SensorFrame
        self.t, self.sent, self.stops = T, [], 0
        self.aux = {}
        self.wheels = None
        self.mech = MechStatus("idle", 4, "ARM_UP", "DONE", arm=ArmFeedback(servo_deg=[90.0] * 5, limits_ok=True))
        self.imu = ImuSample(t=T, q=(1.0, 0.0, 0.0, 0.0), gyro=(0.01, -0.02, 0.3), acc=(0.1, 0.2, 9.8), lin=None, cal=(3, 3, 3, 3), ts_us=77)
        self._frame = SensorFrame

    def read_frame(self):
        import dataclasses
        imu = dataclasses.replace(self.imu, t=self.t)
        return self._frame(t=self.t, link_ok=True, imu_ok=True, imu=imu, imu_batch=[imu], wheels=self.wheels, mech=self.mech, aux=dict(self.aux))

    def apply(self, cmd):
        self.sent.append(cmd)

    def emergency_stop(self):
        self.stops += 1

    def health(self):
        return dict(problems=[], rear_camera="ok")


class Split:
    """Host and brain with the ROS messages between them, without the middleware."""

    def __init__(self, cfg, rover):
        from adapters.ros_io import RosIO
        from autonomy.ioserver import IoServer
        self.rover, self.commands = rover, []
        self.host = IoServer(rover, cfg, "hw", "hardware", 6, clock="wall", host="127.0.0.1", log=lambda m: None)
        state = self.host._state
        self.host._state = lambda f: self.__dict__.update(state=state(f)) or self.state        # what the host sends to the base node
        self.io = RosIO(cfg, lambda c, e: self.commands.append((c, e)), state_timeout_s=60.0, log=lambda m: None, real_rover=True,
                        arm_send=self.arm)
        self.io.mech.timeout_s = 0.3
        self.brain = types.SimpleNamespace(io=self.io, get_logger=lambda: types.SimpleNamespace(warn=pytest.fail))
        self.base = types.SimpleNamespace(offset=OFFSET, clock_source=False, pub_state=self, pub_gate=types.SimpleNamespace(publish=lambda m: None),
                                          pub_joints=types.SimpleNamespace(publish=lambda m: None),
                                          get_logger=lambda: types.SimpleNamespace(warn=pytest.fail),
                                          ep=types.SimpleNamespace(send=lambda d: self.host._on_cmd(json.loads(json.dumps(d))) or True))
        self.brain.pub_arm = types.SimpleNamespace(publish=lambda m: base_node.BaseNode._on_arm(self.base, m))

    def arm(self, d):                                            # /rover/arm
        brain_node.BrainNode._send_arm(self.brain, d)

    def publish(self, msg):                                      # /rover/state
        brain_node.BrainNode._on_state(self.brain, msg)

    def step(self, dt=0.02):
        from autonomy.roslink import nan_to_none, pack_imu
        self.rover.t += dt
        f = self.host.step()
        assert f is not None, "the host cycle failed"
        for s in f.imu_batch:                                    # imu_node: sample + offset
            vals = [math.nan if v is None else float(v) for v in json.loads(json.dumps(nan_to_none(pack_imu(s))))]
            vals[0] += OFFSET
            brain_node.BrainNode._on_imu(self.brain, ImuRaw(sample=vals))
        base_node.BaseNode._on_state(self.base, json.loads(json.dumps(self.state, allow_nan=False)))


@pytest.fixture
def split(tmp_path):
    cfg, _ = hw_cfg(tmp_path)
    return Split(cfg, FakeRover())


class TestCrosses:
    def test_rear_camera_sightings_with_the_time_on_the_brains_clock(self, split):
        split.rover.aux["rear_tags"] = dict(t=T - 0.1, obs=[SIGHTING])
        split.step()
        f = split.io.read_frame()
        d = f.aux["rear_tags"]
        assert d["obs"] == [SIGHTING]
        assert f.t - d["t"] == pytest.approx(0.12, abs=1e-3)             # its age: the core drops anything older than 1 s
        split.step()
        assert split.io.read_frame().aux["rear_tags"]["t"] == d["t"]     # the same picture again is not a new one

    def test_the_core_uses_a_rear_sighting(self, tmp_path):
        from autonomy.app import App
        cfg, ov = hw_cfg(tmp_path, camera_rear={"enabled": True, "verified": True})
        s = Split(cfg, FakeRover())
        app = App(cfg, s.io, profile="hardware", log_dir=None, overrides=ov)
        try:
            for k in range(10):
                s.rover.aux["rear_tags"] = dict(t=s.rover.t - 0.1, obs=[SIGHTING])
                s.step(0.05)
                app.tick()
            assert [o.id for o in app.core.rear_obs] == [1]
        finally:
            app.core.close()
            app.logger.close()

    def test_camera_gravity_with_the_time_on_the_brains_clock(self, split):
        split.rover.aux["cam_gravity"] = (T - 0.05, 0.0, 1.0, 0.0)
        split.step()
        f = split.io.read_frame()
        assert f.t - f.aux["cam_gravity"][0] == pytest.approx(0.07, abs=1e-3)
        assert f.aux["cam_gravity"][1:] == (0.0, 1.0, 0.0)

    def test_imu_gyro_and_accelerometer(self, split):
        split.step()
        f = split.io.read_frame()
        assert f.imu.gyro == (0.01, -0.02, 0.3) and f.imu.acc == (0.1, 0.2, 9.8) and f.imu.lin is None
        assert len(f.imu_batch) == 1 and abs(f.imu.t - f.t) < 1e-3

    def test_raw_encoder_counts_also_without_counts_per_rev(self, split):
        split.rover.aux["enc"] = dict(state="uncalibrated", src="motor", age_s=0.01, hz=50.0, note="", raw=(10, -2, 2 ** 33, 0))
        split.step()
        f = split.io.read_frame()
        assert f.wheels is None and f.aux["enc"]["state"] == "uncalibrated"
        assert list(f.aux["enc"]["raw"]) == [10, -2, 2 ** 33, 0]

    def test_health_and_mechanism_answers(self, split):
        split.rover.mech.state, split.rover.mech.result = "error", "REFUSED, nothing sent: x"
        split.step()
        assert split.io.health()["rear_camera"] == "ok"
        m = split.io.read_frame().mech
        assert (m.state, m.seq, m.action, m.result) == ("error", 4, "ARM_UP", "REFUSED, nothing sent: x")


    def test_arm_feedback_and_the_operators_word(self, split):
        import threading
        said = []
        split.rover.mech.arm.block = "not confirmed"
        board = types.SimpleNamespace(operator=lambda a: said.append(a) or "shoulder at 95.0", st=split.rover.mech, halt_motion=said.append)
        split.step()
        assert split.io.read_frame().mech.arm.block == "not confirmed"
        mech, split.rover.mech = split.rover.mech, board                 # what the host calls; the frames keep their MechStatus
        split.rover.read_frame = lambda f=split.rover._frame: f(t=split.rover.t, link_ok=True, imu_ok=True, mech=mech, imu_batch=[])
        out = []
        th = threading.Thread(target=lambda: out.append(split.io.mech.operator("confirm_home")))
        th.start()
        while th.is_alive():
            split.step()
            time.sleep(0.005)
        assert said == ["confirm_home"] and out == ["shoulder at 95.0"]
        split.io.mech.note_action(3)
        split.io.mech.halt_motion("stopped by the operator")
        split.step()
        assert said[1:] == ["stopped by the operator"]


class TestRefused:
    def test_the_automatic_check_says_what_to_do_instead(self):
        common.stack_dir()
        from autonomy.ros_profile import dashboard_refusal
        from autonomy.selftest import META
        why = dashboard_refusal("/api/selftest", dict(action="run", step="auto_check"), META)
        assert "auto_check" in why and "under ROS" in why and "rover.sh calibrate" in why and "Save fixes" in why

    def run_start(self, tmp_path, arm):
        """Start pressed in the brain of the real rover, with an arm board that is confirmed and free on the host's side."""
        from autonomy.app import App
        cfg, ov = hw_cfg(tmp_path, arm={"enabled": arm}, mission={"zones": {"enabled": False}})
        s = Split(cfg, FakeRover())
        app = App(cfg, s.io, profile="hardware", log_dir=None, overrides=ov)
        try:
            for _ in range(5):
                s.step()
                app.tick()
            app.command("start")
            for _ in range(40):
                s.step()
                app.tick()
            answers = [app.arm_action(dict(action=a)) for a in ("confirm_home", "clear_stop", "jog")] if arm else []
            return app.core.mission, s.commands, answers
        finally:
            app.core.close()
            app.logger.close()

    def test_a_mission_with_a_confirmed_arm_starts(self, tmp_path):
        """Until 2027-01-02 the arm feedback did not cross and every mission with the arm was refused here."""
        m, _, answers = self.run_start(tmp_path, arm=True)
        assert m.running, m.reason
        for a in answers:                                                # a mission runs; the jog is never available under ROS
            assert not a["ok"] and a["reason"]

    def test_the_same_start_without_the_arm_is_accepted(self, tmp_path):
        m, _, _ = self.run_start(tmp_path, arm=False)                    # so the refusal above comes from the arm and nothing else
        assert m.running, m.reason


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class TestLiveNodes:
    def test_state_and_imu_through_running_nodes(self, tmp_path, monkeypatch):
        """base_node and imu_node with their sockets and the ROS middleware; the host is the real IoServer on the real clock."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from caterpillar_interfaces.msg import RoverState
        monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
        ports = {r: free_port() for r in ("base", "lidar", "imu", "camera")}
        monkeypatch.setenv(common.ENV_OVERRIDES, json.dumps({"ros": {"link": {"ports": ports, "reconnect_s": 0.05}}}))
        cfg, _ = hw_cfg(tmp_path, ros={"link": {"ports": ports, "reconnect_s": 0.05}})
        rover = FakeRover()
        rover.t = time.monotonic()
        s = Split(cfg, rover)
        rclpy.init(args=["--ros-args", "-p", "source:=hw"], domain_id=DOMAIN)
        nodes, ex = [], SingleThreadedExecutor()
        try:
            nodes += [base_node.BaseNode(), imu_node.ImuNode(), Node("brain_ears")]
            nodes[2].create_subscription(RoverState, "/rover/state", s.publish, brain_node.RELIABLE)
            nodes[2].create_subscription(ImuRaw, "/imu/raw", lambda m: brain_node.BrainNode._on_imu(s.brain, m), brain_node.RELIABLE100)
            for n in nodes:
                ex.add_node(n)
            s.host.start()
            f, t0 = None, time.monotonic()
            while time.monotonic() - t0 < 20.0:
                rover.t = time.monotonic()
                rover.aux = dict(rear_tags=dict(t=rover.t - 0.1, obs=[SIGHTING]), enc=dict(state="ok", raw=(1, 2, 3, 4)))
                s.host.step()
                ex.spin_once(timeout_sec=0.02)
                f = s.io.read_frame() if s.io.ready else None
                if f is not None and f.imu is not None:
                    break
            assert f is not None and f.imu is not None, "nothing arrived through the nodes"
            assert abs(f.t - time.time()) < 5.0                          # the brain runs on unix time
            assert f.t - f.aux["rear_tags"]["t"] == pytest.approx(0.1, abs=1e-3)
            assert list(f.aux["enc"]["raw"]) == [1, 2, 3, 4]
            np.testing.assert_allclose(f.imu.gyro, rover.imu.gyro)
            np.testing.assert_allclose(f.imu.acc, rover.imu.acc)
        finally:
            s.host.close()
            for n in nodes:
                n.destroy_node()
            ex.shutdown()
            rclpy.try_shutdown()
