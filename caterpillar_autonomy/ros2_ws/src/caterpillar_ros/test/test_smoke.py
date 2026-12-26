"""Smoke tests for caterpillar_ros (colcon test). No network port is opened here and no stack config is loaded: the pure conversions
are tested with plain numbers and the template filling with a small config dict. The live run is checked by hand (ROS_HOWTO.md)."""
import importlib
import json
import math
import os
import time
import types

import numpy as np
import pytest
import yaml

import caterpillar_ros.params as params
from caterpillar_ros import base_node, brain_node, camera_node, depth_cloud_node, imu_node, lidar_node, mission_node, ai_advisor_node
from caterpillar_ros import common
from caterpillar_interfaces.msg import DriveCommand, GateStatus, RoverState


@pytest.fixture
def stack():
    """Tests that need the stack's own classes (autonomy/) need CATERPILLAR_STACK; they are skipped without it, the rest always run."""
    if not os.environ.get("CATERPILLAR_STACK"):
        pytest.skip("CATERPILLAR_STACK not set: the stack's classes are not importable")
    common.stack_dir()
    from autonomy import types as stack_types
    return stack_types

NODE_MODULES = ["caterpillar_ros.base_node", "caterpillar_ros.lidar_node", "caterpillar_ros.imu_node", "caterpillar_ros.camera_node",
                "caterpillar_ros.depth_cloud_node", "caterpillar_ros.brain_node", "caterpillar_ros.mission_node",
                "caterpillar_ros.ai_advisor_node"]


def tiny_cfg():
    """The fields params.py reads, with the webots profile's numbers."""
    return dict(
        robot=dict(length_m=0.24, width_m=0.20, v_max_mps=0.35, w_max_rad_s=1.2),
        safety=dict(accel_mps2=0.6, decel_mps2=0.4, alpha_rad_s2=2.5, alpha_decel_rad_s2=4.0, margin_m=0.12),
        explorer=dict(inflation_margin_m=0.25, footprint_padding_m=0.10, controller="dwb", odom_source="fused", pursuit_inflation_m=0.55,
                      rtabmap=dict(cell_m=0.05, range_max_m=4.0, max_ground_angle_deg=35.0, max_ground_height_m=0.15,
                                   max_obstacle_height_m=1.0, detection_rate_hz=2.0)),
        _world=types.SimpleNamespace(W=9.0, H=5.0),
        markers={0: dict(x=0.1, y=4.9, normal_yaw=-math.pi / 4, center_z=0.45, size_m=0.4),
                 1: dict(x=4.5, y=0.1, normal_yaw=math.pi / 2, center_z=0.45, size_m=0.4)},
        mission=dict(tour=[0, 1], offsets={}),
        terrain=dict(enabled=True, use=dict(planner=True)),
    )


def tiny_with(controller="dwb", odom="fused", terrain=True, planner=True):
    cfg = tiny_cfg()
    cfg["explorer"].update(controller=controller, odom_source=odom)
    cfg["terrain"] = dict(enabled=terrain, use=dict(planner=planner))
    return cfg


def render_explorer(cfg, tmp_path):
    """config/nav2_explorer.yaml as launch/explorer.launch.py fills it: blocks chosen from cfg, tokens filled, parsed."""
    root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")
    path = params.fill_file(os.path.join(root, "nav2_explorer.yaml"), params.values(cfg, use_sim_time=True), out_dir=str(tmp_path),
                            blocks=params.explorer_blocks(cfg))
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    return text, yaml.safe_load(text)


class TestImport:
    def test_every_node_module_imports(self):
        for name in NODE_MODULES:
            importlib.import_module(name)

    def test_entry_points_exist(self):
        for mod in (base_node, lidar_node, imu_node, camera_node, depth_cloud_node, brain_node, mission_node, ai_advisor_node):
            assert callable(mod.main)


class TestConversion:
    def test_stamp_round_trip(self):
        for t in (0.0, 1.5, 12345.678901234):
            assert abs(common.seconds(common.stamp(t)) - t) < 1e-8

    def test_state_to_msg_nan_for_missing_yaw_and_empty_wheels(self):
        s = dict(seq=7, manual=True, link_ok=True, estop=False, imu_ok=False, imu_yaw=None, wheels=None, wheel_pos=None,
                 mech={"state": "idle"}, aux={}, truth=None, health={"problems": []})
        msg = base_node.state_to_msg(s, 2.0)
        assert isinstance(msg, RoverState)
        assert msg.seq == 7 and msg.manual and msg.link_ok and not msg.imu_ok
        assert math.isnan(msg.imu_yaw)
        assert list(msg.wheels) == [] and list(msg.wheel_pos) == []
        assert '"mech"' in msg.extra_json and '"health"' in msg.extra_json

    def test_gate_to_msg_marks_no_command_as_minus_one(self):
        g = base_node.gate_to_msg(dict(v=0.0, w=0.0, blocked=True, held=True, estop=False, manual=False, limit="no command", cmd_age_s=None), 1.0)
        assert isinstance(g, GateStatus)
        assert g.cmd_age_s == -1.0 and g.blocked and g.limit == "no command"

    def test_drive_dict_maps_unset_fields_to_none(self):
        m = DriveCommand(v=0.1, w=-0.2, pwm_override=0, mech_action="", arm_servo=[], reason="x")
        d = common.drive_dict(m)
        assert d["cmd"] == "drive" and d["v"] == pytest.approx(0.1) and d["w"] == pytest.approx(-0.2)
        assert d["pwm_override"] is None and d["mech_action"] is None and d["arm_servo"] is None
        m.pwm_override, m.arm_servo = 51, [10.0, 20.0]
        d = common.drive_dict(m)
        assert d["pwm_override"] == 51 and d["arm_servo"] == [10.0, 20.0]

    def test_point_cloud_round_trip(self):
        from std_msgs.msg import Header
        arr = np.array([[1.0, 2.0, 0.0, 0.5, np.nan], [-0.3, 0.4, 0.0, 0.25, np.nan]], np.float32)
        msg = common.make_cloud(Header(frame_id="base_link"), ["x", "y", "z", "frac", "t_rel"], arr)
        back = common.cloud_array(msg, ["x", "y", "z", "frac", "t_rel"])
        np.testing.assert_allclose(back[:, :4], arr[:, :4])
        assert np.isnan(back[:, 4]).all()

    def test_empty_cloud_round_trip(self):
        from std_msgs.msg import Header
        msg = common.make_cloud(Header(frame_id="map"), ["x", "y", "z"], np.zeros((0, 3), np.float32))
        assert common.cloud_array(msg, ["x", "y", "z"]).shape == (0, 3)


class TestLidar:
    def test_laser_bins_are_nearest_and_inf_where_empty(self):
        lc = dict(yaw_deg=0.0, x_m=0.0, y_m=0.0)
        bins = 360
        inc = 2 * math.pi / bins
        # two points on the +x axis (bin of angle 0), the nearer one must win; one far point beyond range_max is dropped
        xy = np.array([[2.0, 0.0], [1.0, 0.0], [20.0, 0.0]])
        r = lidar_node.laser_scan_arrays(xy, lc, bins, 12.0)
        idx0 = int(round((0.0 + math.pi) / inc)) % bins
        assert r[idx0] == pytest.approx(1.0)
        assert np.isinf(r).sum() == bins - 1

    def test_laser_frame_applies_mount(self):
        lc = dict(yaw_deg=0.0, x_m=0.5, y_m=0.0)
        r = lidar_node.laser_scan_arrays(np.array([[1.5, 0.0]]), lc, 360, 12.0)
        assert r[int(round(math.pi / (2 * math.pi / 360))) % 360] == pytest.approx(1.0)

    def test_scan_cloud_arrays_sets_frac_and_t_rel(self, stack):
        scan = stack.LidarScan(t=10.0, xy=np.array([[1.0, 0.0], [0.0, 1.0]]), n_raw=2, frac=np.array([0.0, 1.0]), t0=9.9)
        arr = lidar_node.scan_cloud_arrays(scan)
        assert arr.shape == (2, 5)
        np.testing.assert_allclose(arr[:, 3], [0.0, 1.0])
        assert arr[0, 4] == pytest.approx(-0.1, abs=1e-6)

    def test_scan_without_frac_or_t0_is_nan(self, stack):
        scan = stack.LidarScan(t=1.0, xy=np.zeros((3, 2)))
        arr = lidar_node.scan_cloud_arrays(scan)
        assert np.isnan(arr[:, 3]).all() and np.isnan(arr[:, 4]).all()


class TestImu:
    def test_sample_mapping_and_orientation_unknown(self):
        vals = [1.0, 1.0, 0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.0, 0.0, 9.8, 0.0, 0.0, 0.0, 3333.0, 0.0]
        d = imu_node.sample_to_data(vals, 0.01, 1e6)
        assert d["qw"] == 1.0 and d["gyro"] == [0.1, 0.2, 0.3]
        assert d["orientation_covariance"][0] == 0.01
        nan = [math.nan] * 16
        d = imu_node.sample_to_data(nan, 0.01, 1e6)
        assert d["orientation_covariance"][0] == -1.0 and d["gyro"] == [0.0, 0.0, 0.0]

    def test_covariance_marks_known_axes(self):
        c = imu_node.covariance([False, False, True], 0.01, 1e6)
        assert c[8] == 0.01 and c[0] == 1e6 and c[4] == 1e6


class TestDepth:
    def test_deproject_centre_pixel_is_on_axis(self):
        mm = np.full((4, 6), 2000, np.uint16)
        pts = depth_cloud_node.deproject(mm, fx=100.0, fy=100.0, cx=0.0, cy=0.0, stride=1, min_range=0.15, max_range=5.0)
        assert pts.shape == (24, 3)
        assert np.allclose(pts[:, 2], 2.0)

    def test_deproject_drops_invalid_and_out_of_range(self):
        mm = np.array([[0, 100, 2000, 60000]], np.uint16)
        pts = depth_cloud_node.deproject(mm, 100.0, 100.0, 0.0, 0.0, 1, 0.15, 5.0)
        assert pts.shape[0] == 1

    def test_depth_mm_round_trip(self):
        d = np.array([[0.0, 1.234, np.nan, 2.0]], np.float32)
        mm = camera_node.depth_mm(d)
        assert mm.dtype == np.dtype("<u2")
        assert list(mm[0]) == [0, 1234, 0, 2000]

    def test_hfov_intrinsics_centre_is_image_centre(self):
        w, h, fx, fy, cx, cy = camera_node.hfov_intrinsics(640, 480, math.radians(60))
        assert cx == 320.0 and cy == 240.0
        assert fx == pytest.approx(320.0 / math.tan(math.radians(30)))


class TestBrainHelper:
    def test_grid_data_occupied_free_unknown(self):
        g = types.SimpleNamespace(L=np.array([[1.0, -1.0, 0.0]]), thresh=0.6, prior=np.array([[False, False, False]]),
                                  blind=np.array([[False, False, False]]), terrain=np.array([[False, False, False]]))
        assert list(brain_node.grid_data(g)) == [100, 0, -1]

    def test_grid_data_prior_is_occupied_even_when_free_evidence(self):
        g = types.SimpleNamespace(L=np.array([[-2.0]]), thresh=0.6, prior=np.array([[True]]),
                                  blind=np.array([[False]]), terrain=np.array([[False]]))
        assert list(brain_node.grid_data(g)) == [100]

    def test_crater_disc_is_filled_and_inside_radius(self):
        pts = brain_node.crater_disc(1.0, 2.0, 0.3)
        assert len(pts) > 10
        assert np.all(np.hypot(pts[:, 0] - 1.0, pts[:, 1] - 2.0) <= 0.3 + 1e-9)

    def test_proxy_replaces_app_command_and_routes_start(self):
        sent, calls = [], []

        class App:
            def command(self, name, arg=None):
                calls.append(name)
        app = App()
        app.command = brain_node.Proxy(app, sent.append).command      # as brain_node installs it: GUI and website both use app.command
        app.command("start")
        assert sent == ["start"] and calls == []
        app.command("stop")                                            # must reach the original, not itself
        assert sent == ["start", "stop"] and calls == ["stop"]


class _Future:
    def __init__(self, value=None):
        self.value, self.callbacks = value, []

    def add_done_callback(self, fn):
        self.callbacks.append(fn)

    def result(self):
        return self.value

    def finish(self, value):
        self.value = value
        for fn in self.callbacks:
            fn(self)


class _Handle:
    def __init__(self, accepted=True):
        self.accepted, self.cancelled, self.result_future = accepted, False, _Future()

    def cancel_goal_async(self):
        self.cancelled = True

    def get_result_async(self):
        return self.result_future


class _Client:
    def __init__(self):
        self.sent, self.ready = [], True

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        f = _Future()
        self.sent.append((goal, f))
        return f


class _Logger:
    def __init__(self):
        self.lines = []

    def __getattr__(self, name):
        return lambda msg, **kw: self.lines.append((name, msg))


class _Clock:
    def now(self):
        return types.SimpleNamespace(to_msg=lambda: None)


def explorer_stub(stack, route_on=True):
    """A brain_node stand-in that runs the REAL explorer methods of BrainNode against fake Nav2 clients (no ROS graph, no network)."""
    from autonomy.explorer import ActionChooser, ActionSlot, ExternalDrive
    ex = dict(cmd_ttl_s=0.4, goal_resend_m=0.3, retry_s=2.0, max_fails=3, silent_s=6.0, blocked_s=8.0, route_resend_m=0.10, route_goal_tol_m=0.15,
              cancel_wait_s=3.0)
    cfg = dict(explorer=ex, terrain=dict(route=dict(max_age_s=4.0)))
    node = types.SimpleNamespace(now=time.monotonic)         # BrainNode.now at real time
    node.cfg = cfg
    node.nav_client, node.follow_client = _Client(), _Client()
    node.chooser, node.slot = ActionChooser(cfg, use_route=route_on), ActionSlot(ex["cancel_wait_s"])
    node._want, node._handles, node._once, node._map_wait, node._pose_epoch = None, {}, set(), 0.0, 0
    ext = ExternalDrive(cfg)
    node.core = types.SimpleNamespace(ext=ext, t_prev=10.0, pose_epoch=0, route=types.SimpleNamespace(result=None),
                                      ekf=types.SimpleNamespace(initialised=True, x=np.array([1.0, 2.0, 0.0])))
    node.core.ext.results = []
    node.app = types.SimpleNamespace(lock=__import__("threading").RLock(), core=node.core)
    node.get_logger, node.get_clock = (lambda: _Logger()), (lambda: _Clock())
    node.plan_frame, node.cleared = "map", []
    node._frame_pose = lambda frame: (1.0, 2.0, 0.0)
    node._restart_maps = lambda: None
    node._clear_costmaps = lambda: node.cleared.append(1)
    for name in ("_log_once", "_tick_explorer", "_advance_want", "_send_explorer_goal", "_send_follow", "_start_action", "_cancel_inflight",
                 "_cancel_all_handles", "_on_goal_response", "_on_goal_result", "_report_send"):
        setattr(node, name, getattr(brain_node.BrainNode, name).__get__(node))
    return node


def drive_goal(node, t, key=("w:g", 1), S=(4.0, 0.0)):
    from autonomy.mathutil import Pose2D
    node.core.t_prev = t
    node.core.ext.drive(t, key, S, None, Pose2D(1.0, 2.0, 0.0))


class TestExplorerActions:
    """brain_node's explorer methods with fake Nav2 clients: which action goes out, one at a time, and whose result counts."""

    def route(self, node, t, dy=0.0, ok=True):
        goal = node.core.ext.goal["world"]
        path = [(1.0 + 0.12 * i, 2.0 + dy) for i in range(34)]
        node.core.route.result = dict(t=t, goal=goal, ok=ok, path=path if ok else [], mode="optimal")

    def test_no_route_sends_navigate_to_pose(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()
        assert len(n.nav_client.sent) == 1 and not n.follow_client.sent

    def test_fresh_route_goes_out_as_follow_path_in_frame_odom(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        self.route(n, 10.0)
        n._tick_explorer()
        assert not n.nav_client.sent and len(n.follow_client.sent) == 1
        g = n.follow_client.sent[0][0]
        assert g.controller_id == "FollowPath" and g.path.header.frame_id == "odom" and len(g.path.poses) == 34
        assert g.path.poses[0].pose.orientation.w == pytest.approx(1.0)                # heading along +x

    def test_route_switch_cancels_first_and_sends_after_the_cancel_answer(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()                                                   # NavigateToPose out
        h = _Handle()
        n.nav_client.sent[0][1].finish(h)                                    # accepted
        self.route(n, 10.5)
        drive_goal(n, 10.5)
        n._tick_explorer()
        assert h.cancelled and not n.follow_client.sent                      # the old one is cancelled; the new one waits
        n._tick_explorer()
        assert not n.follow_client.sent
        h.result_future.finish(types.SimpleNamespace(status=brain_node.GoalStatus.STATUS_CANCELED))   # its answer
        n._tick_explorer()
        assert len(n.follow_client.sent) == 1 and len(n.nav_client.sent) == 1
        assert n.core.ext.results == []                                      # our own cancel is not a failure

    def test_a_rejected_or_old_result_never_reaches_the_new_goal(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()
        h = _Handle()
        n.nav_client.sent[0][1].finish(h)
        self.route(n, 10.5)
        n._tick_explorer()
        h.result_future.finish(types.SimpleNamespace(status=brain_node.GoalStatus.STATUS_ABORTED))     # the old action ended by itself
        assert n.core.ext.results == [] and n.core.ext.fails == 0           # superseded: not reported
        n._tick_explorer()
        assert len(n.follow_client.sent) == 1
        h2 = _Handle()
        n.follow_client.sent[0][1].finish(h2)
        h2.result_future.finish(types.SimpleNamespace(status=brain_node.GoalStatus.STATUS_ABORTED))    # the current one fails: counted once
        assert n.core.ext.fails == 1 and len(n.core.ext.results) == 1

    def test_velocities_count_from_the_acceptance_on(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()
        n.core.ext.set_cmd(0.2, 0.0, 10.0)                                   # the smoother still runs out for the goal before
        assert n.core.ext._cmd is None
        n.nav_client.sent[0][1].finish(_Handle())
        n.core.ext.set_cmd(0.2, 0.0, 10.0)
        assert n.core.ext._cmd is not None

    def test_a_goal_cancelled_before_it_was_accepted_never_opens_the_slot(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()
        n.core.ext.idle(10.1)
        n._tick_explorer()
        h = _Handle()
        n.nav_client.sent[0][1].finish(h)
        n.core.ext.set_cmd(0.2, 0.0, 10.2)
        assert h.cancelled and n.core.ext._cmd is None

    def test_nav2_is_killed_in_mid_leg(self, stack):
        """The manager and the servers fall silent, no result ever comes: our own driver has the leg after 2 s, the slot is free again, Nav2 is asked to come
        back, and what it still sends is not heard."""
        from autonomy.config import load_config
        from autonomy.explorer import NavWatch
        from autonomy.ladder import Env
        from autonomy.mathutil import Pose2D
        from autonomy.native import NativeDrive
        n = explorer_stub(stack)
        ex = n.cfg["explorer"]
        ex.update(native_fallback=True, ladder=dict(enabled=True, blocked_s=0.8, silent_s=3.0))
        n.core.ext = ext = type(n.core.ext)(dict(n.cfg, robot=dict(length_m=0.5, width_m=0.51)))
        nat = NativeDrive(load_config(profile="webots"))
        clock = [10.0]
        n.now, n.navwatch, n._nav_answer = (lambda: clock[0]), NavWatch(n.cfg), None
        alive, asked = [True], []

        def answer(value):
            return types.SimpleNamespace(add_done_callback=lambda f: f(types.SimpleNamespace(result=lambda: value)) if alive[0] else None)
        n.cli_active = types.SimpleNamespace(service_is_ready=lambda: True, call_async=lambda r: answer(types.SimpleNamespace(success=True)))
        n.cli_manage = types.SimpleNamespace(service_is_ready=lambda: True, call_async=lambda r: asked.append(r.command) or answer(None))
        n.mapwatch = None                                                    # Nav2 plans in odom
        for name in ("_tick_navwatch", "_on_nav_active", "_nav2_ok"):
            setattr(n, name, getattr(brain_node.BrainNode, name).__get__(n))
        n._tick_navwatch()                                                   # the first tick asks, the next one has the answer
        handle, killed, native_at, out = _Handle(), None, None, None
        for i in range(700):                                                 # 35 s
            t = clock[0] = n.core.t_prev = 10.0 + 0.05 * i
            if i % 20 == 0:
                n._tick_navwatch()
            pose = Pose2D(1.0, 2.0, 0.0)
            if ext.goal is not None:
                self.route(n, t)
            nat.look(t, pose, n.core.route.result, (5.0, 2.0), (4.0, 0.0), None)
            out, why = ext.drive(t, ("w:g", 1), (4.0, 0.0), None, pose, dt=0.05, env=Env(route=n.core.route.result), native=nat)
            assert why is None
            if i % 2 == 0:
                n._tick_explorer()
            sent = n.follow_client.sent + n.nav_client.sent
            if sent and not n._handles and not ext.native and killed is None:
                sent[-1][1].finish(handle)
            if t < 14.0:
                ext.set_cmd(0.2, 0.0, t)
            else:
                killed, alive[0] = killed or t, False
            if ext.native and native_at is None:
                native_at = t
        assert killed is not None and 1.8 < native_at - killed < 2.4
        assert out[0] > 0.1 and handle.cancelled
        assert not ext.ready and asked[0] == brain_node.ManageLifecycleNodes.Request.RESET
        ext.set_cmd(0.9, 0.0, clock[0])
        assert ext._cmd is None

    def test_navigator_stop_cancels_and_forgets_the_goal(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()
        h = _Handle()
        n.nav_client.sent[0][1].finish(h)
        n.core.ext.idle(11.0)
        n._tick_explorer()
        assert h.cancelled and n._want is None and n.chooser.cur is None
        n.core.t_prev = 12.0
        n._tick_explorer()
        assert len(n.nav_client.sent) == 1 and not n.follow_client.sent      # nothing is sent behind the navigator's back

    def test_route_errors_fall_back_to_navigate_to_pose(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n.core.route.result = dict(t=10.0, goal=n.core.ext.goal["world"], ok=True, path=[(0.0, 0.0), "garbage"])
        n._tick_explorer()
        assert len(n.nav_client.sent) == 1 and not n.follow_client.sent and not n.chooser.use_route

    def test_server_not_ready_keeps_the_want(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        self.route(n, 10.0)
        n.follow_client.ready = False
        n._tick_explorer()
        assert n._want is not None and not n.follow_client.sent
        n.follow_client.ready = True
        n._tick_explorer()
        assert n._want is None and len(n.follow_client.sent) == 1

    def test_a_late_accept_of_a_forgotten_action_is_cancelled(self, stack):
        n = explorer_stub(stack)
        drive_goal(n, 10.0)
        n._tick_explorer()
        late = _Handle()
        n.slot.finished(1)                                                  # the slot forgot send 1
        n.nav_client.sent[0][1].finish(late)
        assert late.cancelled


class TestParams:
    def test_tour_goals_stand_off_in_front_of_each_tag(self):
        cfg = tiny_cfg()
        goals = mission_node.tour_goals(cfg)
        assert [g[0] for g in goals] == [0, 1]
        tag, x, y, yaw = goals[0]
        m = cfg["markers"][0]
        assert math.hypot(x - m["x"], y - m["y"]) == pytest.approx(1.0)
        assert yaw == pytest.approx(m["normal_yaw"] + math.pi)

    def test_collision_boxes_sit_in_front_of_the_footprint(self):
        cfg = tiny_cfg()
        stop, slow = params.collision_boxes(cfg)
        hl = 0.12
        assert len(stop) == 4 and all(len(p) == 2 for p in stop)           # pairs, as Nav2 Jazzy reads them
        assert min(p[0] for p in stop) > hl
        assert max(p[0] for p in slow) > max(p[0] for p in stop)

    def test_templates_fill_to_valid_yaml(self, tmp_path):
        import os
        root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")
        vals = params.values(tiny_cfg(), use_sim_time=True)
        for name in ("nav2_params.yaml", "collision_monitor.yaml", "costmap_viz.yaml", "nav2_explorer.yaml", "rtabmap_explorer.yaml"):
            blocks = params.explorer_blocks(tiny_cfg()) if name == "nav2_explorer.yaml" else None
            path = params.fill_file(os.path.join(root, name), vals, out_dir=str(tmp_path), blocks=blocks)
            with open(path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
            assert isinstance(data, dict) and data
        with open(os.path.join(tmp_path, "nav2_params.yaml"), "r", encoding="utf-8") as f:
            nav2 = yaml.safe_load(f)
        assert nav2["controller_server"]["ros__parameters"]["use_sim_time"] is True
        footprint = json.loads(nav2["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
        assert footprint[0] == [0.12, 0.1] and len(footprint) == 4
        glob = nav2["global_costmap"]["global_costmap"]["ros__parameters"]
        assert glob["width"] == 9 and glob["height"] == 5
        assert isinstance(glob["width"], int) and isinstance(glob["height"], int)   # Nav2 Jazzy: integer metres

    def test_explorer_footprint_padding_zero_is_the_old_footprint_and_radius(self):
        cfg = tiny_cfg()
        cfg["explorer"]["footprint_padding_m"] = 0.0
        assert params.padded_footprint_points(cfg) == params.footprint_points(cfg)
        old = math.hypot(0.12, 0.10) + 0.5 * 0.12 + 0.25                   # the formula before the padding existed
        assert params.explorer_inflation_m(cfg) == pytest.approx(old)
        assert params.values(cfg, use_sim_time=True)["__INFLATION__"] == f"{old:.2f}"

    def test_explorer_footprint_padding_grows_every_side_and_keeps_the_radius_consistent(self):
        cfg = tiny_cfg()                                                    # padding 0.10
        assert params.padded_footprint_points(cfg) == [[0.22, 0.20], [0.22, -0.20], [-0.22, -0.20], [-0.22, 0.20]]
        assert params.footprint_points(cfg)[0] == [0.12, 0.10]              # the native Nav2 / viz footprint is untouched
        assert params.explorer_inflation_m(cfg) == pytest.approx(math.hypot(0.12, 0.10) + 0.06 + 0.25)   # total does not grow
        cfg["explorer"]["footprint_padding_m"] = 1.0                        # floor: never below the padded inscribed radius
        assert params.explorer_inflation_m(cfg) == pytest.approx(1.10)
        cfg["explorer"]["footprint_padding_m"] = -0.01
        with pytest.raises(ValueError):
            params.padded_footprint_points(cfg)

    def test_explorer_template_uses_the_padded_footprint(self, tmp_path):
        import os
        root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")
        path = params.fill_file(os.path.join(root, "nav2_explorer.yaml"), params.values(tiny_cfg(), use_sim_time=True), out_dir=str(tmp_path),
                                blocks=params.explorer_blocks(tiny_cfg()))
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
        for costmap in ("local_costmap", "global_costmap"):
            fp = json.loads(data[costmap][costmap]["ros__parameters"]["footprint"])
            assert fp[0] == [0.22, 0.2] and len(fp) == 4

    # ---- explorer.controller: dwb (today's parameters) | pursuit (Smac 2D + Regulated Pure Pursuit), the floor-map layer
    def test_dwb_is_the_setup_before_pursuit(self, tmp_path):
        text, d = render_explorer(tiny_with("dwb"), tmp_path)
        assert not [ln for ln in text.splitlines() if ln.strip().startswith("#@")] and not params.TOKEN.findall(text)
        fp = d["controller_server"]["ros__parameters"]["FollowPath"]
        assert fp["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
        assert fp["primary_controller"] == "dwb_core::DWBLocalPlanner"
        assert fp["max_vel_x"] == pytest.approx(0.35) and fp["critics"][0] == "RotateToGoal"
        assert d["planner_server"]["ros__parameters"]["GridBased"] == dict(plugin="nav2_navfn_planner::NavfnPlanner", tolerance=0.3,
                                                                             use_astar=False, allow_unknown=True)
        old_radius = math.hypot(0.12, 0.10) + 0.5 * 0.12 + 0.25
        for cm, layers in (("local_costmap", ["obstacle_layer", "hazard_layer", "inflation_layer"]),
                           ("global_costmap", ["static_layer", "obstacle_layer", "hazard_layer", "inflation_layer"])):
            c = d[cm][cm]["ros__parameters"]
            assert c["plugins"] == layers
            assert c["inflation_layer"]["inflation_radius"] == pytest.approx(round(old_radius, 2))
            assert "terrain_layer" not in c and "trinary_costmap" not in c

    def test_dwb_does_not_change_when_the_terrain_switches_change(self, tmp_path):
        base = render_explorer(tiny_with("dwb", terrain=False), tmp_path)[1]
        assert render_explorer(tiny_with("dwb", terrain=True), tmp_path)[1] == base         # the layer is a pursuit-only extra

    def test_pursuit_has_the_trial_numbers(self, tmp_path):
        text, d = render_explorer(tiny_with("pursuit", terrain=False), tmp_path)
        assert not [ln for ln in text.splitlines() if ln.strip().startswith("#@")] and not params.TOKEN.findall(text)
        fp = d["controller_server"]["ros__parameters"]["FollowPath"]
        assert fp["plugin"] == "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
        assert fp["allow_reversing"] is False
        assert fp["desired_linear_vel"] == pytest.approx(0.35) and fp["rotate_to_heading_angular_vel"] == pytest.approx(1.2)
        assert (fp["lookahead_dist"], fp["min_lookahead_dist"], fp["max_lookahead_dist"]) == (0.6, 0.3, 0.9)
        assert fp["regulated_linear_scaling_min_radius"] == 0.9 and fp["use_cost_regulated_linear_velocity_scaling"] is False
        assert "primary_controller" not in fp
        gb = d["planner_server"]["ros__parameters"]["GridBased"]
        assert gb["plugin"] == "nav2_smac_planner::SmacPlanner2D" and gb["tolerance"] == 0.125 and gb["cost_travel_multiplier"] == 2.0
        for cm in ("local_costmap", "global_costmap"):
            assert d[cm][cm]["ros__parameters"]["inflation_layer"]["inflation_radius"] == pytest.approx(0.55)
        assert d["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"][0] == "static_layer"        # RTAB-Map's /map stays

    def test_pursuit_with_the_floor_map_uses_it_instead_of_the_rtab_map(self, tmp_path):
        text, d = render_explorer(tiny_with("pursuit"), tmp_path)
        for cm in ("local_costmap", "global_costmap"):
            c = d[cm][cm]["ros__parameters"]
            near = ["obstacle_layer"] if cm == "local_costmap" else []              # depth marks only near the rover (docs/PLAN_NAV.md)
            assert c["plugins"] == ["terrain_layer"] + near + ["hazard_layer", "inflation_layer"]             # before the inflation layer
            assert "static_layer" not in c                                                                    # RTAB-Map must not overrule it on hills
            assert c["trinary_costmap"] is False and c["use_maximum"] is True       # costmap-level: the layer's own name would be ignored
            tl = c["terrain_layer"]
            assert tl["plugin"] == "nav2_costmap_2d::StaticLayer" and tl["map_topic"] == brain_node.TERRAIN_COSTS_TOPIC
            assert tl["map_subscribe_transient_local"] is True
            assert "trinary_costmap" not in tl and "use_maximum" not in tl
            assert c["inflation_layer"]["inflate_unknown"] is False
        assert d["global_costmap"]["global_costmap"]["ros__parameters"]["track_unknown_space"] is False

    def test_the_floor_map_layer_needs_every_switch(self):
        assert params.terrain_layer_on(tiny_with("pursuit"))
        assert not params.terrain_layer_on(tiny_with("dwb"))
        assert not params.terrain_layer_on(tiny_with("pursuit", odom="raw"))        # frame odom is the arena frame only when fused: nothing published
        assert not params.terrain_layer_on(tiny_with("pursuit", terrain=False))
        assert not params.terrain_layer_on(tiny_with("pursuit", planner=False))
        assert params.explorer_blocks(tiny_with("pursuit")) == {"pursuit", "terrain", "depth", "nolidar", "cleanmap"}
        assert params.explorer_blocks(tiny_with("dwb", terrain=False)) == {"dwb", "noterrain", "depth", "nolidar", "rawmap"}

    def test_a_wrong_controller_name_is_an_error(self):
        cfg = tiny_with("pure_pursuit")
        with pytest.raises(ValueError):
            params.explorer_controller(cfg)
        with pytest.raises(ValueError):
            params.values(cfg, use_sim_time=True)

    def test_select_blocks(self):
        text = "a: 1\n#@if dwb\nb: 2\n#@endif\n#@if pursuit\nb: 3\n#@endif\nc: 4\n"
        assert params.select_blocks(text, {"dwb"}) == "a: 1\nb: 2\nc: 4\n"
        assert params.select_blocks(text, {"pursuit"}) == "a: 1\nb: 3\nc: 4\n"
        assert params.select_blocks("x: 1\n", set()) == "x: 1\n"
        both = chr(10).join(("#@if dwb depth", "x: 1", "#@endif"))              # two names = both must be on
        assert params.select_blocks(both, {"dwb"}) == "" and params.select_blocks(both, {"dwb", "depth"}) == "x: 1"
        for bad in ("#@if dwb\nx: 1\n", "#@endif\n", "#@if nope\n#@endif\n", "#@if dwb\n#@if pursuit\n#@endif\n#@endif\n"):
            with pytest.raises(ValueError):
                params.select_blocks(bad, {"dwb"})
        with pytest.raises(ValueError):
            params.select_blocks("x: 1\n", {"typo"})

    def test_brain_node_actions_match_the_template(self, tmp_path):
        d = render_explorer(tiny_with("pursuit"), tmp_path)[1]
        assert brain_node.FOLLOW_ACTION == "follow_path" and brain_node.NAV2_ACTION == "navigate_to_pose"
        cs = d["controller_server"]["ros__parameters"]
        assert brain_node.FOLLOW_CONTROLLER_ID in cs["controller_plugins"]
        assert brain_node.FOLLOW_GOAL_CHECKER_ID in cs["goal_checker_plugins"]
        assert brain_node.FOLLOW_PROGRESS_CHECKER_ID in cs and "plugin" in cs[brain_node.FOLLOW_PROGRESS_CHECKER_ID]

    def test_fill_refuses_a_missing_token(self):
        with pytest.raises(ValueError):
            params.fill("a: __NOT_THERE__", {})

    def test_fill_refuses_a_token_left_over(self):
        with pytest.raises(ValueError):
            params.fill("a: __X__", {"__X__": "__Y__"})

    def test_hint_dict_is_the_core_format(self, stack):
        from autonomy.ai.advisor import Advice
        a = Advice("marker", 3.5)
        a.seen, a.conf, a.bearing = True, 0.9, 0.5
        d = ai_advisor_node.hint_dict(a)
        assert d["cmd"] == "hint" and d["task"] == "marker" and d["img_t"] == 3.5
        assert d["bearing_deg"] == pytest.approx(math.degrees(0.5))


class TestRobotModel:
    """caterpillar_description/urdf/rover.urdf.xacro (CAD export BOT_URDF, 2026-12-19) and /joint_states belong together."""

    def model(self):
        xacro = pytest.importorskip("xacro")
        import xml.etree.ElementTree as ET
        src = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "caterpillar_description"))
        text = xacro.process_file(os.path.join(src, "urdf", "rover.urdf.xacro")).toxml()
        return src, ET.fromstring(text)

    def test_every_moving_joint_is_published_and_inside_its_limits(self):
        _, r = self.model()
        moving = {j.get("name"): j for j in r.findall("joint") if j.get("type") != "fixed"}
        assert set(moving) == set(base_node.WHEELS) | set(base_node.ARM_POSE) | {"gate_slide_joint"}
        for name, pos in base_node.ARM_POSE.items():
            lim = moving[name].find("limit")
            assert float(lim.get("lower")) <= pos <= float(lim.get("upper")), name

    def test_every_mesh_exists(self):
        src, r = self.model()
        names = [m.get("filename") for m in r.iter("mesh")]
        assert len(names) == 11
        for n in names:
            assert os.path.isfile(n.replace("package://caterpillar_description", src)), n


def launch_module(name):
    import importlib.util
    f = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "launch", name)
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def nodes_of(m, **conf):
    """{executable: (respawns, ends the run)} of a launch file's build()."""
    from launch import LaunchContext
    from launch_ros.actions import Node
    c = LaunchContext()
    c.launch_configurations.update(source="sim", stage="-1", use_sim_time="false", **conf)
    return {n.node_executable: (bool(n._ExecuteLocal__respawn), bool(n._ExecuteLocal__on_exit)) for n in m.build(c) if isinstance(n, Node)}


def test_a_dead_explorer_node_is_started_again_and_does_not_take_the_stack_down(stack):
    m = launch_module("explorer.launch.py")
    nodes = nodes_of(m)
    assert set(nodes) == set(m.NAV2_NODES) | {"lifecycle_manager", "rtabmap"}
    assert set(nodes.values()) == {(True, False)}
    with open(m.__file__, encoding="utf-8") as f:
        assert "Shutdown(" not in f.read()


def test_only_the_brain_and_the_motors_end_an_explorer_run(stack):
    m = launch_module("bringup.launch.py")
    nodes = nodes_of(m, nav="explorer", rviz="false", gui="false", dashboard="false")
    assert {k for k, (_, ends) in nodes.items() if ends} == {"base_node", "brain_node"}
    assert not nodes["base_node"][0] and not nodes["brain_node"][0]
    assert nodes["depth_cloud_node"] == (True, False)
    assert nodes_of(m, nav="nav2", rviz="false", gui="false", dashboard="false")["depth_cloud_node"] == (False, True)      # there Nav2 alone sees obstacles


@pytest.mark.parametrize("how", ["killed", "hangs"])
def test_a_real_process_that_is_killed_or_hangs_comes_back(tmp_path, how):
    """The launch code of RTAB-Map with a small real process in its place."""
    import signal
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, TimerAction, EmitEvent, OpaqueFunction
    from launch.events import Shutdown
    m, log = launch_module("explorer.launch.py"), tmp_path / "pids"
    code = f"import os, time, signal\nopen({str(log)!r}, 'a').write(str(os.getpid()) + chr(10))\nwhile True:\n    print('update', flush=True)\n    time.sleep(0.2)"
    p = ExecuteProcess(cmd=["python3", "-c", code], respawn=True, respawn_delay=0.2)

    def hurt(_c):
        os.kill(int(log.read_text().split()[0]), signal.SIGKILL if how == "killed" else signal.SIGSTOP)
    ls = LaunchService()
    ls.include_launch_description(LaunchDescription(m.kill_when_silent(p, "it", 1.0, 0.3) + [
        p, TimerAction(period=1.5, actions=[OpaqueFunction(function=hurt)]), TimerAction(period=5.0, actions=[EmitEvent(event=Shutdown(reason="test over"))])]))
    ls.run()
    assert len(log.read_text().split()) == 2                                 # started again once, and then left alone


def test_a_dead_rtabmap_takes_nav2_off_the_wheel_only_where_it_plans_in_its_frame(stack):
    from autonomy.explorer import MapWatch
    from autonomy.config import load_config
    n = explorer_stub(stack)
    clock, st = [100.0], [types.SimpleNamespace(sec=1, nanosec=0)]
    n.now, n.navwatch, n.mapwatch = (lambda: clock[0]), types.SimpleNamespace(active=True), MapWatch(n.cfg)
    n.tf_buffer = types.SimpleNamespace(lookup_transform=lambda *a, **k: types.SimpleNamespace(header=types.SimpleNamespace(stamp=st[0])))
    n._rtab_pose = lambda: (1.0, 2.0, 0.0)
    for name in ("_tick_mapwatch", "_nav2_ok"):
        setattr(n, name, getattr(brain_node.BrainNode, name).__get__(n))
    n._tick_mapwatch()
    assert n.core.ext.ready
    clock[0] += 1.2                                                          # TF still answers with the old one
    n._tick_mapwatch()
    assert not n.core.ext.ready
    n.mapwatch = None
    assert n._nav2_ok()
    fused = load_config(profile="webots", overrides=dict(depth=dict(enabled=True), terrain=dict(enabled=True, use=dict(planner=True)), explorer=dict(controller="pursuit", odom_source="fused")))
    assert params.plan_frame(fused) == "odom"                                # the default of the runs: no frame `map` anywhere in Nav2
    f = params.fill_file(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "nav2_explorer.yaml"), params.values(fused, False), blocks=params.explorer_blocks(fused))
    with open(f, encoding="utf-8") as fh:
        text = "\n".join(line.split("#")[0] for line in fh)
    assert "global_frame: map" not in text and "map_topic: /map" not in text and "global_frame: odom" in text


def test_nav2_does_not_creep_into_the_goal_and_brakes_no_harder_than_we_do(stack):
    from autonomy.config import load_config
    for profile in ("webots", "hardware"):
        cfg = load_config(profile=profile, overrides=dict(depth=dict(enabled=True)))
        v, slow = float(cfg["robot"]["v_max_mps"]), params.pursuit_slow_m(cfg)
        assert v * v / slow <= float(cfg["approach"]["decel_mps2"]) + 1e-9
        share = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "nav2_explorer.yaml")
        f = yaml.safe_load(open(params.fill_file(share, params.values(cfg, False), blocks=params.explorer_blocks(cfg)), encoding="utf-8"))
        p = f["controller_server"]["ros__parameters"]["FollowPath"]
        assert p["approach_velocity_scaling_dist"] == pytest.approx(slow, abs=1e-3)
        d, t = 0.5, 0.0                                                      # the last 0.5 m down to our arrival tolerance
        while d > 0.12:
            d, t = d - 0.01 * max(p["min_approach_linear_velocity"], min(v, v * d / p["approach_velocity_scaling_dist"])), t + 0.01
        assert t < 0.38 / v + 2.2
    cfg["robot"]["v_max_mps"] = 0.6                                          # a faster rover needs a longer way, whatever the file says
    assert params.pursuit_slow_m(cfg) == pytest.approx(0.36 / float(cfg["approach"]["decel_mps2"]))
