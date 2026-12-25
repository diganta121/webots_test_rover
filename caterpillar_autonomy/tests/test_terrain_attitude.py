"""Which attitude the floor map believes (terrain/attitude.py), the clock of aux on the ROS path, one camera mount, forgotten things in the blind zone.
Every case happened on the real rover (docs/REAL_DATA_FLOOR_MAP.md)."""
import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

from adapters.realsense import ImuFusion
from adapters.ros_io import shift_aux
from autonomy.config import load_config
from autonomy.imu import ImuMount
from autonomy.terrain import synth
from autonomy.terrain.attitude import AccelGate, AttitudeTracker, up_in_camera
from autonomy.terrain.runtime import TerrainRuntime
from autonomy.types import ImuSample
from tests import IsolatedTest

MOUNT = dict(x_m=0.2, y_m=0.0, z_m=0.66, pitch_deg=0.0)
INTR = (96.75, 96.75, 80.0, 60.0)


def quat(roll=0.0, pitch=0.0):
    """Sensor = robot axes; roll > 0 left side up, pitch > 0 nose up (rad)."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(-pitch / 2), math.sin(-pitch / 2)
    return (cp * cr, cp * sr, sp * cr, -sp * sr)


def sample(t, roll=0.0, pitch=0.0, acc=9.7, gyro=0.0):
    return ImuSample(t=t, q=quat(roll, pitch), gyro=(0.0, gyro, 0.0), acc=(0.0, 0.0, acc))


def cfg_for(**terrain):
    t = {"enabled": True, "route": {"enabled": True}, "use": {"planner": True, "safety": True, "speed": False}}
    t.update(terrain)
    return load_config(profile="webots", overrides={"terrain": t, "depth": dict(MOUNT, enabled=True), "imu": {"mount_matrix": np.eye(3).tolist()}})


class Rig:
    """TerrainRuntime with a made-up rover: the camera looks at `scene`, the IMU says what it is told."""

    def __init__(self, scene=None, pose=(2.0, 2.5, 0.0), found=False, **terrain):
        self.cfg = cfg_for(**terrain)
        self.rt, self.scene, self.pose, self.t, self.events = TerrainRuntime(self.cfg, self.event), scene or synth.Scene(), pose, 0.0, []
        self.core = NS(imu=NS(sample=None, mount=ImuMount(self.cfg), fresh=lambda t: True), live_warn={}, pose_found=found, zonemap=None,
                       hist=NS(pose_at=lambda t: self.pose, delta=lambda t: (0.0, 0.0, 0.0)), mission=NS(zone=NS(active=False)),
                       ekf=NS(initialised=True, x=np.array(pose), pos_std=0.03), _event=self.event, _event_once=lambda k, m, *a: self.event(m))
        self.k = 0

    def event(self, msg, *a, **k):
        self.events.append(msg)

    def run(self, seconds, imu, lag=0.1, slope=0.0, scene=None):
        """imu(t) -> ImuSample or None. slope: real nose-up attitude (rad) of the rover."""
        out = None
        for _ in range(int(round(seconds / 0.1))):
            self.t += 0.1
            batch = [s for s in (imu(self.t - 0.05), imu(self.t)) if s is not None]
            self.core.imu.sample = batch[-1] if batch else self.core.imu.sample
            self.core.ekf.x = np.array(self.pose)
            if batch:
                self.core.imu.roll, self.core.imu.pitch, _ = self.core.imu.mount.attitude(batch[-1].q)
            C, R = synth.camera_pose((self.pose[0], self.pose[1], 0.0), self.pose[2], MOUNT, slope)
            d = synth.render_depth(scene or self.scene, C, R, 160, 120, noise=(0.001, 0.002), seed=self.k, t=self.t - lag, intr=INTR, dt=0.03)
            self.k += 1
            out = self.rt.step(d, NS(t=self.t, aux={}, imu_batch=batch), self.core, self.t)
        return out


class SourceTests(unittest.TestCase):
    def test_a_quarter_of_g_is_not_gravity(self):
        g = AccelGate()
        for k in range(30):
            g.feed(0.02 * k, 2.45)
        self.assertTrue(g.bad)
        for k in range(30, 140):                                       # back to normal: believed again only after recover_s
            g.feed(0.02 * k, 9.7)
        self.assertTrue(g.bad)
        for k in range(140, 320):
            g.feed(0.02 * k, 9.7)
        self.assertFalse(g.bad)

    def test_bumps_and_a_sensor_that_reads_9_6_are_fine(self):
        g, rs = AccelGate(), np.random.default_rng(0)
        for k in range(1000):
            self.assertFalse(g.feed(0.02 * k, np.array([0.0, 0.0, 9.6]) + rs.normal(0, 4.0, 3)))       # the length of one sample: 11.5 on average

    def test_attitude_of_the_moment_of_the_picture(self):
        a = AttitudeTracker()
        imu = NS(sample=None, mount=ImuMount(None), fresh=lambda t: True)
        for k in range(50):                                            # pitching at 0.2 rad/s
            s = sample(0.02 * k, pitch=0.004 * k, gyro=0.2)
            imu.sample = s
            a.observe(NS(t=s.t, aux={}, imu_batch=[s]), NS(imu=imu))
        self.assertAlmostEqual(a.at(0.51, MOUNT, now=0.98).pitch, 0.102, delta=1e-3)
        self.assertAlmostEqual(a.at(0.98, MOUNT).pitch, 0.196, delta=1e-3)

    def test_a_jump_the_gyro_did_not_turn_is_not_believed(self):
        a = AttitudeTracker()
        imu = NS(sample=None, mount=ImuMount(None), fresh=lambda t: True)
        for k in range(100):
            s = sample(0.02 * k, pitch=0.0 if k < 50 else 0.2, gyro=0.01)
            imu.sample = s
            a.observe(NS(t=s.t, aux={}, imu_batch=[s]), NS(imu=imu))
        self.assertIsNone(a.at(1.98, MOUNT))
        self.assertIn("jumped 11 deg", a.problem)
        for k in range(100, 160):
            s = sample(0.02 * k, pitch=0.2, gyro=0.01)
            a.observe(NS(t=s.t, aux={}, imu_batch=[s]), NS(imu=imu))
        self.assertAlmostEqual(a.at(3.1, MOUNT).pitch, 0.2, delta=1e-6)

    def test_no_imu_at_all_is_level_as_before(self):
        self.assertEqual(AttitudeTracker().at(1.0, MOUNT).src, "static")


class FusionTests(unittest.TestCase):
    def run_fusion(self, f, t0, seconds, acc):
        for k in range(int(seconds * 200)):
            t = t0 + 0.005 * k
            f.add_accel(t, acc)
            f.add_gyro(t, (0.01, 0.0, 0.0))                            # 0.6 deg/s of bias
        return t0 + seconds

    def test_wrong_accelerometer_gives_no_gravity_and_says_so(self):
        f = ImuFusion()
        t = self.run_fusion(f, 0.0, 5.0, (0.0, 0.0, 2.45))
        self.assertIsNone(f.gravity_down())
        self.assertEqual(f.last.cal[2], 0)
        self.assertFalse(f.status()["accel_ok"])
        t = self.run_fusion(f, t, 30.0, (0.0, 0.0, 2.45))
        t = self.run_fusion(f, t, 6.0, (0.0, 0.0, 9.7))                 # it works again: the drift of half a minute is gone at once
        self.assertLess(np.degrees(np.arccos(-f.gravity_down()[2])), 0.5)
        self.assertEqual(f.last.cal[2], 3)


class MapTests(IsolatedTest):
    def test_wrong_gravity_falls_back_to_the_floor_and_does_not_stop(self):
        """2026-12-12: |a| 2.45, the attitude 25 deg off and drifting, 99 % of the pictures gave a stop on flat floor."""
        def imu(t):
            return sample(t, roll=math.radians(25.0 + 0.1 * t), acc=2.45, gyro=0.002)
        r = Rig()
        p = r.run(4.0, imu)
        self.assertEqual(r.rt.last["att"], "plane")
        self.assertEqual(len(p), 0)
        self.assertIn("accelerometer reads 2.5", r.core.live_warn["terrain_attitude"])
        old = Rig(attitude={"tracker": False}, blind={"looks": 0})       # the code before: this is what it prevents
        self.assertGreater(len(old.run(4.0, imu)), 20)

    def test_nothing_left_writes_nothing_holds_and_comes_back(self):
        r = Rig(attitude={"plane": False})
        p = r.run(5.0, lambda t: sample(t, roll=0.5, acc=2.45))
        self.assertEqual((len(p), int(r.rt.emap.seen.sum()), r.rt.last["att"]), (0, 0, "none"))
        self.assertIn("accelerometer", r.rt.hold(r.t))
        r.rt.cfg["terrain"]["use"]["safety"] = False                   # only recording: no reason to stand
        self.assertEqual(r.rt.hold(r.t), "")
        r.rt.cfg["terrain"]["use"]["safety"] = True
        r.run(6.0, lambda t: sample(t))
        self.assertEqual((r.rt.hold(r.t), r.rt.last["att"]), ("", "bno055"))
        self.assertGreater(int(r.rt.emap.seen.sum()), 200)
        self.assertNotIn("terrain_attitude", r.core.live_warn)

    # ---- floor offset
    ERR = math.radians(1.8)

    def rig(self, **k):
        fo = {"enabled": True}
        fo.update(k.pop("fo", {}))
        return Rig(attitude={"floor_offset": fo}, **k)

    def test_offset_is_learned_in_the_start_zone_and_levels_the_map(self):
        r = self.rig(found=True)
        r.core.zonemap = NS(probs=lambda x, y, s: {"start": 0.99})
        r.run(2.0, lambda t: sample(t, pitch=-self.ERR))
        self.assertFalse(r.rt.att.offset.value)                        # not at once
        r.run(4.0, lambda t: sample(t, pitch=-self.ERR))
        self.assertAlmostEqual(math.degrees(r.rt.att.offset.value["bno055"][1]), 1.8, delta=0.1)
        self.assertTrue(any("start zone" in e and "+1.8" in e for e in r.events), r.events)
        e = r.rt.emap
        self.assertLess(float(np.abs(e.h[e.seen]).max()), 0.05)        # 1.8 deg would be 9 cm at 3 m

    def test_never_learned_on_a_slope(self):
        """The IMU is right, the rover stands on a 2 deg slope: nothing tells that from an error of the sensor, so nothing is learned, whatever the wait."""
        s = synth.Scene(base=(math.tan(math.radians(2.0)), 0.0, 0.0))
        r = self.rig(scene=s, pose=(0.0, 0.0, 0.0))
        r.core.hist.pose_at = lambda t: (2.0, 2.5, r.pose[2])          # (map position; the picture is taken at 0, 0)
        r.run(6.0, lambda t: sample(t))
        r.pose = (0.0, 0.0, math.radians(120.0))
        r.run(1.0, lambda t: sample(t, gyro=0.5))                      # turning
        r.run(6.0, lambda t: sample(t))                                # the other way round the floor leans the other way
        self.assertFalse(r.rt.att.offset.value)

    def test_two_headings_with_the_same_answer_are_enough(self):
        r = self.rig()
        r.run(5.0, lambda t: sample(t, pitch=-self.ERR))
        self.assertFalse(r.rt.att.offset.value)
        r.pose = (2.0, 2.5, math.radians(90.0))
        r.run(1.0, lambda t: sample(t, pitch=-self.ERR, gyro=0.5))
        r.run(5.0, lambda t: sample(t, pitch=-self.ERR))
        self.assertAlmostEqual(math.degrees(r.rt.att.offset.value["bno055"][1]), 1.8, delta=0.1)

    def test_too_large_is_refused_and_reported(self):
        r = self.rig(found=True)
        r.core.zonemap = NS(probs=lambda x, y, s: {"start": 0.99})
        r.run(5.0, lambda t: sample(t, pitch=-math.radians(6.0)))
        self.assertFalse(r.rt.att.offset.value)
        self.assertIn("more than 3 deg", r.core.live_warn["terrain_attitude"])

    # ---- blind zone
    def test_a_person_walking_past_is_forgotten(self):
        r = Rig()
        r.run(1.0, lambda t: sample(t))
        r.run(0.3, lambda t: sample(t), scene=synth.Scene().box(2.6, 2.8, 2.3, 2.7, 1.2))      # legs 0.4 m in front of the camera
        near = r.rt.emap.h[r.rt.emap.seen].max()
        self.assertGreater(near, 0.5)
        p = r.run(5.0, lambda t: sample(t))
        self.assertLess(float(r.rt.emap.h[r.rt.emap.seen].max()), 0.1)
        self.assertEqual(len(p), 0)
        self.assertGreater(r.rt.forgotten, 0)
        r = Rig(blind={"looks": 0})                                     # without the rule it stays
        r.run(1.0, lambda t: sample(t))
        r.run(0.3, lambda t: sample(t), scene=synth.Scene().box(2.6, 2.8, 2.3, 2.7, 1.2))
        r.run(5.0, lambda t: sample(t))
        self.assertGreater(float(r.rt.emap.h[r.rt.emap.seen].max()), 0.3)

    def test_a_stone_the_rover_drove_up_to_stays(self):
        """0.2 m high, seen from 1.6 m on at 0.15 m/s, then 6 s in front of the bumper where the camera looks over it."""
        r = Rig(scene=synth.Scene().box(4.0, 4.2, 2.4, 2.6, 0.2), pose=(2.2, 2.5, 0.0))
        for _ in range(80):
            r.pose = (r.pose[0] + 0.015, 2.5, 0.0)
            r.run(0.1, lambda t: sample(t))
        r.run(6.0, lambda t: sample(t))
        ix, iy = r.rt.emap.world_to_cell(np.array([4.02, 4.07]), np.array([2.5, 2.5]))
        self.assertGreater(float(r.rt.emap.h[iy, ix].max()), 0.15)
        self.assertTrue(r.rt.emap.seen[iy, ix].any())


class ClockTests(unittest.TestCase):
    def test_times_inside_aux_move_with_the_state(self):
        aux = dict(clock=100.0, cam_gravity=[99.98, 0.0, 1.0, 0.0], rear_vo=dict(t=99.9, t_prev=99.8, ok=True), rear_tags=dict(t=99.5, obs=[]), ch5=1000)
        o = shift_aux(aux, 1.8e9)
        self.assertAlmostEqual(o["cam_gravity"][0], 1.8e9 - 0.02, delta=1e-5)
        self.assertAlmostEqual(o["rear_vo"]["t"] - o["rear_vo"]["t_prev"], 0.1, delta=1e-5)
        self.assertAlmostEqual(o["rear_tags"]["t"], 1.8e9 - 0.5, delta=1e-5)
        self.assertEqual((o["ch5"], "clock" in o), (1000, False))
        self.assertEqual(aux["cam_gravity"][0], 99.98)
        self.assertEqual(shift_aux(dict(cam_gravity=[1.0, 0, 1, 0]), 5.0)["cam_gravity"][0], 1.0)      # a host from before: untouched

    def test_gravity_is_used_on_the_ros_path(self):
        from adapters.ros_io import RosIO
        io, a = RosIO({}, lambda c, e: None, wall=lambda: 0.0), AttitudeTracker()
        for k in range(20):
            g = -up_in_camera(3.0, 0.0)
            io.on_state(1.8e9 + 0.05 * k, dict(link_ok=True, aux=dict(clock=50.0 + 0.05 * k, cam_gravity=[49.99 + 0.05 * k, *map(float, g)])))
            f = io.read_frame()
            a.observe(f, None)
        r = a.at(f.t - 0.15, dict(MOUNT, pitch_deg=1.0))
        self.assertEqual(r.src, "realsense")
        self.assertAlmostEqual(math.degrees(r.pitch), -2.0, delta=1e-3)


class OneMountTests(IsolatedTest):
    def load(self, **over):
        over.setdefault("camera", {})["source"] = "realsense"
        c = load_config(profile="hardware", overrides=over)
        return c, [w for w in c["_config_warnings"] if "one device" in w]

    def test_one_block_for_both(self):
        c, w = self.load()
        for k in ("y_m", "z_m", "pitch_deg", "roll_deg"):
            self.assertEqual(c["camera"][k], c["depth"][k], k)
            self.assertEqual(c["camera"][k], c["realsense_mount"][k], k)
        self.assertEqual(w, [])

    def test_depth_stays_cautious_until_the_forward_place_is_measured(self):
        c, _ = self.load()
        self.assertEqual((c["depth"]["x_m"], c["camera"]["x_m"]), (0.0, 0.2))       # obstacles count as 20 cm nearer: the rover stops earlier, never later
        self.assertTrue(any("not measured" in w for w in c["_config_notes"]))
        c, _ = self.load(realsense_mount={"x_verified": True})
        self.assertEqual(c["depth"]["x_m"], 0.2)

    def test_the_old_camera_height_is_refused_loudly(self):
        c, w = self.load(camera={"z_m": 0.366})
        self.assertEqual((c["camera"]["z_m"], c["depth"]["z_m"]), (0.66, 0.66))
        self.assertEqual(len(w), 1)
        self.assertIn("camera.z_m = 0.366 contradicts", w[0])

    def test_a_floor_calibration_counts_for_both(self):
        c, w = self.load(depth={"z_m": 0.6, "pitch_deg": -5.6}, camera={"z_m": 0.6, "pitch_deg": -5.6})
        self.assertEqual((c["camera"]["z_m"], c["camera"]["pitch_deg"], w), (0.6, -5.6, []))

    def test_a_calibration_wins_over_the_block_of_the_field_file(self):
        c, w = self.load(realsense_mount={"z_m": 0.66}, depth={"z_m": 0.60}, camera={"z_m": 0.60})
        self.assertEqual((c["camera"]["z_m"], c["depth"]["z_m"]), (0.6, 0.6))
        self.assertIn("realsense_mount.z_m = 0.66 contradicts", w[0])
        c, w = self.load(realsense_mount={"z_m": 0.66}, depth={"z_m": 0.60})      # only one side: a leftover
        self.assertEqual((c["camera"]["z_m"], c["depth"]["z_m"], len(w)), (0.66, 0.66, 1))

    def test_other_cameras_keep_their_own(self):
        c = load_config(profile="hardware", overrides={"camera": {"source": "webcam", "z_m": 0.4}})
        self.assertEqual((c["camera"]["z_m"], c["depth"]["z_m"]), (0.4, 0.66))


if __name__ == "__main__":
    unittest.main()
