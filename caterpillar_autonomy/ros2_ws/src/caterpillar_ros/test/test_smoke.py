"""Smoke tests for caterpillar_ros (colcon test). No network port is opened here and no stack config is loaded: the pure conversions
are tested with plain numbers and the template filling with a small config dict. The live run is checked by hand (ROS_HOWTO.md)."""
import importlib
import json
import math
import os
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
        explorer=dict(inflation_margin_m=0.25, footprint_padding_m=0.10,
                      rtabmap=dict(cell_m=0.05, range_max_m=4.0, max_ground_angle_deg=35.0, max_ground_height_m=0.15,
                                   max_obstacle_height_m=1.0, detection_rate_hz=2.0)),
        _world=types.SimpleNamespace(W=9.0, H=5.0),
        markers={0: dict(x=0.1, y=4.9, normal_yaw=-math.pi / 4, center_z=0.45, size_m=0.4),
                 1: dict(x=4.5, y=0.1, normal_yaw=math.pi / 2, center_z=0.45, size_m=0.4)},
        mission=dict(tour=[0, 1], offsets={}),
    )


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
            path = params.fill_file(os.path.join(root, name), vals, out_dir=str(tmp_path))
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
        path = params.fill_file(os.path.join(root, "nav2_explorer.yaml"), params.values(tiny_cfg(), use_sim_time=True), out_dir=str(tmp_path))
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
        for costmap in ("local_costmap", "global_costmap"):
            fp = json.loads(data[costmap][costmap]["ros__parameters"]["footprint"])
            assert fp[0] == [0.22, 0.2] and len(fp) == 4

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
