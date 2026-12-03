"""A11: several YOLO models on their own threads (mocked: no network, no GPU, no weights), class mapping, projection into the
ObstacleMap, graceful degradation without ultralytics, the arena zone readout + pose plausibility, and the multi-pass AprilTag merge.
python -m unittest tests.test_vision_models -v"""
import math
import os
import sys
import time
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy import yolo as ymod  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.narrate import narrate_context  # noqa: E402
from autonomy.sim.kinsim import KinSim  # noqa: E402
from autonomy.vision import CameraModel, TagDetector, _Raw, _pass_image, ground_to_pixel, merge_detections  # noqa: E402
from autonomy.yolo import Detection, ModelRunner, Spec, YoloManager, map_class, pick_device  # noqa: E402
from autonomy.zones import PoseCheck, ZoneMap, wall_ranges  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402


def hw_cfg(**yolo):
    """Hardware profile with the shipped three models, a clean arena and YOLO switched on."""
    y = {"enabled": True, "backend": "ultralytics"}
    y.update(yolo)
    return load_config(profile="hardware", stage=4, overrides={"yolo": y, "sim": {"obstacles": [], "craters": []}})


class FakeBackend:
    """Stands in for a loaded ultralytics model: returns [(class name, conf, box)] for every image."""
    device, imgsz, note = "cpu", 416, ""

    def __init__(self, spec, out=None, delay=0.0):
        self.spec, self.out, self.delay, self.calls, self.confs = spec, out or [], delay, 0, []
        self.names = {0: "x"}

    def detect(self, bgr, conf):
        self.calls += 1
        self.confs.append(conf)
        if self.delay:
            time.sleep(self.delay)
        return list(self.out)


def box_at(cfg, cam, fwd, left, w=60, h=110):
    """A pixel box whose bottom-centre lies on the floor point (fwd, left) in the robot frame."""
    u, v = ground_to_pixel(cam, cfg["camera"], fwd, left)
    return (u - w / 2, v - h, u + w / 2, v)


class ClassMapTests(unittest.TestCase):
    def test_exact_lower_wildcard_unknown(self):
        cm = {"person": "obstacle", "Rock": "rock", "boulder": "ROCK", "skip": "ignore"}
        self.assertEqual(map_class("person", cm), "obstacle")
        self.assertEqual(map_class("rock", cm), None)                     # keys are matched exactly, then in lower case (not the other way round)
        self.assertEqual(map_class("Rock", cm), "rock")
        self.assertEqual(map_class("boulder", cm), "rock")                # values are case-insensitive
        self.assertIsNone(map_class("skip", cm))
        self.assertIsNone(map_class("chair", cm))                         # not in the map, policy ignore
        self.assertEqual(map_class("chair", cm, "obstacle_in_path"), "unknown")
        self.assertEqual(map_class("chair", cm, "obstacle"), "obstacle")
        self.assertEqual(map_class("chair", cm, "label"), "label")
        self.assertEqual(map_class("0", {"*": "crater"}), "crater")       # the pothole model's single class is called "0"
        self.assertIsNone(map_class("x", {"x": "nonsense"}))              # a typo in the config drops the class instead of crashing

    def test_shipped_models_map_as_the_spec_says(self):
        cfg = hw_cfg()
        ym = YoloManager(cfg, CameraModel.from_config(cfg), backend_factory=lambda s: FakeBackend(s), inline=True)
        pot = ym.runners["pothole"].spec
        obj = ym.runners["objects"].spec
        d = ym.classify(pot, [("0", 0.9, (1, 2, 3, 4))])
        self.assertEqual([x.kind for x in d], ["crater"])                 # pothole -> crater
        d = ym.classify(obj, [("person", 0.8, (0, 0, 1, 1)), ("chair", 0.7, (0, 0, 1, 1)), ("cup", 0.5, (0, 0, 1, 1))])
        self.assertEqual([x.kind for x in d], ["obstacle", "unknown", "unknown"])    # person = obstacle; the rest only if in the path
        self.assertEqual([x.model for x in d], ["objects"] * 3)
        d = ym.classify(ym.runners["rocks"].spec, [("rock", 0.9, (0, 0, 1, 1)), ("crater", 0.9, (0, 0, 1, 1)), ("tree", 0.9, (0, 0, 1, 1))])
        self.assertEqual([x.kind for x in d], ["rock", "crater"])


class ProjectionTests(unittest.TestCase):
    def setUp(self):
        self.cfg = hw_cfg()
        # tilted 5 deg DOWN: with the profile's 10 deg up the floor nearer than ~2.6 m is not in the image at all, and the
        # boxes below would lie outside the picture (they are cut-off boxes now: CutBoxTests)
        self.cfg["camera"]["pitch_deg"] = 5.0
        self.cam = CameraModel.from_config(self.cfg)
        self.bk = {}

        def factory(spec):
            self.bk[spec.name] = FakeBackend(spec, self.out.get(spec.name, []))
            return self.bk[spec.name]
        self.factory = factory
        self.out = {}

    def manager(self):
        return YoloManager(self.cfg, self.cam, backend_factory=self.factory, inline=True)

    def run_once(self, ym, t=1.0, pose=(0.0, 0.0, 0.0)):
        ym.submit(np.zeros((720, 1280, 3), np.uint8), t, pose)
        out = []
        p = ym.poll()
        while p:
            out.append(p)
            p = ym.poll()
        return {p["model"]: p for p in out}

    def test_person_pothole_and_unknown_objects_land_in_the_obstacle_map(self):
        self.out = {"objects": [("person", 0.9, box_at(self.cfg, self.cam, 2.0, 0.0)),
                                ("suitcase", 0.8, box_at(self.cfg, self.cam, 1.2, 0.1)),         # in the path -> obstacle
                                ("chair", 0.8, box_at(self.cfg, self.cam, 2.2, 1.5))],           # well to the side -> only a label
                    "pothole": [("0", 0.8, box_at(self.cfg, self.cam, 2.5, -0.3, w=90, h=40))]}
        ym = self.manager()
        res = self.run_once(ym)
        o = res["objects"]
        kinds = sorted((d["kind"], d["label"]) for d in o["disc"])
        self.assertEqual(kinds, [("obstacle", "person"), ("obstacle", "suitcase")])
        person = next(d for d in o["disc"] if d["label"] == "person")
        self.assertAlmostEqual(person["x"], 2.0 + 0.25, delta=0.12)                       # feet at 2.0 m, the disc centre one radius farther
        self.assertAlmostEqual(person["y"], 0.0, delta=0.08)
        self.assertTrue(person["dyn"])                                                      # people move: they expire
        self.assertEqual({s["label"] for s in o["seen"]}, {"person", "suitcase", "chair"})   # the narrative / labels know about all three
        crater = res["pothole"]["disc"][0]
        self.assertEqual(crater["kind"], "crater")
        self.assertAlmostEqual(crater["x"], 2.5, delta=0.35)
        self.assertFalse(crater["dyn"])
        for p in res.values():
            ym.integrate(p, self.cam.hfov, pose=(0.0, 0.0, 0.0), delta=(0.0, 0.0, 0.0))
        its = {(i["kind"], i.get("label")): i for i in ym.map.items}
        self.assertIn(("obstacle", "person"), its)
        self.assertIn(("crater", "0"), its)
        self.assertTrue(its[("obstacle", "person")]["dyn"])
        self.assertEqual(its[("crater", "0")]["src"], "yolo:pothole")

    def test_result_is_moved_to_now_like_a_tag_sighting(self):
        self.out = {"objects": [("person", 0.9, box_at(self.cfg, self.cam, 2.0, 0.0))]}
        ym = self.manager()
        p = self.run_once(ym)["objects"]
        # the rover drove 0.5 m forward while the network ran: the person is where it was, only 1.5 m ahead of the NEW pose
        ym.integrate(p, self.cam.hfov, pose=(0.5, 0.0, 0.0), delta=(0.5, 0.0, 0.0))
        it = ym.map.items[0]
        self.assertAlmostEqual(it["x"], 2.25, delta=0.12)
        # and without the correction it would have been wrongly 0.5 m too far
        ym2 = self.manager()
        ym2.integrate(self.run_once(ym2)["objects"], self.cam.hfov, pose=(0.5, 0.0, 0.0))
        self.assertAlmostEqual(ym2.map.items[0]["x"], 2.75, delta=0.12)
        # a turn: 90 deg left during the inference
        ym3 = self.manager()
        ym3.integrate(self.run_once(ym3)["objects"], self.cam.hfov, pose=(0.0, 0.0, math.pi / 2), delta=(0.0, 0.0, math.pi / 2))
        self.assertAlmostEqual(ym3.map.items[0]["x"], 2.25, delta=0.12)
        self.assertAlmostEqual(ym3.map.items[0]["y"], 0.0, delta=0.12)

    def test_per_model_switch_confidence_and_rate_limit(self):
        self.out = {"objects": [("person", 0.9, box_at(self.cfg, self.cam, 2.0, 0.0))], "pothole": []}
        self.cfg["yolo"]["models"]["pothole"]["every_s"] = 1.0
        self.cfg["yolo"]["models"]["objects"]["every_s"] = 0.1
        self.cfg["yolo"]["models"]["objects"]["conf"] = 0.77
        ym = self.manager()
        img = np.zeros((720, 1280, 3), np.uint8)
        for k in range(10):
            ym.submit(img, 5.0 + 0.1 * k, (0, 0, 0))                                     # 1 s of frames at 10 Hz
        self.assertEqual(self.bk["objects"].calls, 10)                                    # every 0.1 s
        self.assertEqual(self.bk["pothole"].calls, 1)                                     # once per second
        self.assertEqual(set(self.bk["objects"].confs), {0.77})                           # its own confidence reaches the network
        self.cfg["yolo"]["models"]["objects"]["enabled"] = False                         # the dashboard switch acts at once
        n = self.bk["objects"].calls
        ym.submit(img, 20.0, (0, 0, 0))
        self.assertEqual(self.bk["objects"].calls, n)
        self.assertEqual(self.bk["pothole"].calls, 2)
        self.assertEqual({m["name"]: m["state"] for m in ym.models_status()}["objects"], "off")

    def test_dynamic_things_expire_and_models_only_judge_their_own_landmarks(self):
        ym = self.manager()
        ym.map.observe("obstacle", 2.0, 0.0, 0.25, 0.9, 1.0, "yolo:objects", "person", True)
        ym.map.observe("crater", 3.0, 1.0, 0.3, 0.9, 1.0, "yolo:pothole", "0", False)
        ym.map.items[1]["hits"] = 2
        self.assertEqual(ym.map.prune_dynamic(3.0, 6.0), 0)
        self.assertEqual(ym.map.prune_dynamic(8.0, 6.0), 1)                               # the person is forgotten, the crater stays
        self.assertEqual([i["kind"] for i in ym.map.items], ["crater"])
        for _ in range(30):                                                               # the ROCK model looks at the crater and sees nothing
            ym.map.mark_missed((0.0, 0.0, 0.0), 1.0, 5.0, set(), only_src="yolo")
        self.assertEqual(len(ym.map.items), 1)
        for _ in range(30):                                                               # the pothole model looking and missing does remove it
            ym.map.mark_missed((0.0, 0.0, 0.0), 1.0, 5.0, set(), only_src="yolo:pothole")
        self.assertEqual(len(ym.map.items), 0)
        ym.map.observe("obstacle", 1.0, 1.0, 0.25, 0.9, 1.0, "yolo:objects", "person", True)
        import tempfile
        f = os.path.join(tempfile.mkdtemp(), "o.json")
        ym.map.save(f)
        with open(f) as fh:
            self.assertEqual(fh.read().strip(), "[]")                                     # a person is never saved to the map memory


class ThreadedRunnerTests(unittest.TestCase):
    def test_each_model_has_its_own_thread_and_a_slow_one_does_not_block_the_others(self):
        cfg = hw_cfg()
        cam = CameraModel.from_config(cfg)
        slow = {"pothole": 0.6}

        def factory(spec):
            return FakeBackend(spec, [("person", 0.9, box_at(cfg, cam, 2.0, 0.0))] if spec.name == "objects" else [], delay=slow.get(spec.name, 0.0))
        ym = YoloManager(cfg, cam, backend_factory=factory, inline=False)
        try:
            img = np.zeros((720, 1280, 3), np.uint8)
            t0 = time.monotonic()
            got = {}
            k = 0
            while time.monotonic() - t0 < 3.0:
                ts = time.monotonic()
                ym.submit(img, ts, (0, 0, 0))
                self.assertLess(time.monotonic() - ts, 0.05)                                # submit never waits for a network
                p = ym.poll()
                while p:
                    got[p["model"]] = got.get(p["model"], 0) + 1
                    p = ym.poll()
                k += 1
                time.sleep(0.03)
            self.assertGreater(got.get("objects", 0), 4)                                     # ~3 s / 0.3 s
            self.assertTrue(1 <= got.get("pothole", 0) <= 5)                                 # busy 0.6 s per image
            names = {th.name for th in __import__("threading").enumerate()}
            self.assertTrue({"yolo-objects", "yolo-pothole"} <= names)
            st = {m["name"]: m for m in ym.models_status()}
            self.assertEqual(st["objects"]["state"], "ok")
            self.assertEqual(st["objects"]["device"], "cpu")
            self.assertGreater(st["pothole"]["ms"], 500)
        finally:
            ym.close()


class DegradationTests(unittest.TestCase):
    def test_no_ultralytics_installed(self):
        cfg = hw_cfg()
        with mock.patch.object(ymod, "_have_ultralytics", lambda: False):
            ym = YoloManager(cfg, CameraModel.from_config(cfg))
        self.assertEqual(ym.kind, "none")
        self.assertIn("not installed", ym.error)
        self.assertIn("pip install ultralytics", ym.error)
        ym.submit(np.zeros((720, 1280, 3), np.uint8), 1.0, (0, 0, 0))                       # must be a harmless no-op
        self.assertIsNone(ym.poll())
        self.assertTrue(ym.problems())                                                      # shown on the health panel
        self.assertTrue(all(m["state"] == "error" for m in ym.models_status()))

    def test_import_error_while_loading_and_missing_weights(self):
        cfg = hw_cfg()
        cam = CameraModel.from_config(cfg)

        def factory(spec):
            if spec.name == "pothole":
                raise ImportError("No module named 'torch'")
            if spec.name == "objects":
                return ymod.UltralyticsBackend(spec, YOLO=object)                         # the weights file of 'rocks' does not exist
            raise FileNotFoundError("weights not found: models/rocks_craters.pt")
        ym = YoloManager(cfg, cam, backend_factory=factory, inline=True)
        ym.submit(np.zeros((720, 1280, 3), np.uint8), 1.0, (0, 0, 0))
        st = {m["name"]: m for m in ym.models_status()}
        self.assertEqual(st["pothole"]["state"], "error")
        self.assertIn("pip install ultralytics", st["pothole"]["error"])
        self.assertTrue(st["pothole"]["problem"])
        self.assertEqual(st["rocks"]["state"], "error")
        self.assertFalse(st["rocks"]["problem"])                                            # your own rock weights are optional: not a "problem"
        self.assertNotEqual(ym.kind, "sim")
        self.assertTrue(any("pothole" in p for p in ym.problems()))

    def test_one_failing_model_does_not_stop_the_others(self):
        cfg = hw_cfg()
        cam = CameraModel.from_config(cfg)

        def factory(spec):
            if spec.name != "objects":
                raise RuntimeError("boom")
            return FakeBackend(spec, [("person", 0.9, box_at(cfg, cam, 2.0, 0.0))])
        ym = YoloManager(cfg, cam, backend_factory=factory, inline=True)
        ym.submit(np.zeros((720, 1280, 3), np.uint8), 1.0, (0, 0, 0))
        p = ym.poll()
        self.assertEqual(p["model"], "objects")
        self.assertEqual(ym.kind, "ultralytics")
        self.assertIn("boom", ym.error)

    def test_inference_exception_is_contained(self):
        cfg = hw_cfg()
        cam = CameraModel.from_config(cfg)

        class Bad(FakeBackend):
            def detect(self, bgr, conf):
                raise ValueError("bad frame")
        ym = YoloManager(cfg, cam, backend_factory=lambda s: Bad(s), inline=True)
        ym.submit(np.zeros((720, 1280, 3), np.uint8), 1.0, (0, 0, 0))                       # no exception out of submit
        self.assertEqual(ym.poll()["disc"], [])

    def test_core_runs_with_everything_missing(self):
        """The whole core with YOLO on, no ultralytics: it steps, the status says why, nothing raises."""
        with mock.patch.object(ymod, "_have_ultralytics", lambda: False):
            r = run_mission(4, secs=3, start=front_of_cfg(1, 2.5), overrides={"yolo": {"enabled": True, "backend": "ultralytics"}})
        st = r["core"].status
        self.assertNotIn("error", st)
        self.assertEqual(st["yolo"]["backend"], "none")
        self.assertIn("not installed", st["yolo"]["error"])
        self.assertTrue(all(m["state"] == "error" for m in st["yolo"]["models"]))

    def test_device_choice(self):
        no = dict(ok=True, version="2.x+cpu", cuda=False, gpu="", error="")
        yes = dict(ok=True, version="2.x+cu128", cuda=True, gpu="RTX 4050", error="")
        self.assertEqual(pick_device("", no)[0], "cpu")
        self.assertEqual(pick_device("auto", yes)[0], "cuda:0")
        self.assertEqual(pick_device("cpu", yes)[0], "cpu")
        self.assertEqual(pick_device("0", yes)[0], "cuda:0")
        dev, note = pick_device("0", no)
        self.assertEqual(dev, "cpu")
        self.assertIn("no CUDA", note)
        self.assertEqual(pick_device("", dict(ok=False, version="", cuda=False, gpu="", error="No module named torch"))[0], "cpu")

    def test_backend_picks_gpu_size_and_cpu_size(self):
        class FakeYOLO:
            def __init__(self, path):
                self.names = {0: "a"}
                self.calls = []

            def predict(self, img, **kw):
                self.calls.append(kw)
                return [type("R", (), {"boxes": []})()]
        spec = Spec("objects", {"imgsz": 640, "imgsz_cpu": 416, "device": "", "torch_threads": 2},
                    {"model": os.path.abspath(__file__), "conf": 0.3})            # any existing file stands in for the weights
        cpu = ymod.UltralyticsBackend(spec, FakeYOLO, dict(ok=False, version="", cuda=False, gpu="", error="x"))
        self.assertEqual((cpu.device, cpu.imgsz), ("cpu", 416))
        gpu = ymod.UltralyticsBackend(spec, FakeYOLO, dict(ok=True, version="1", cuda=True, gpu="g", error=""))
        self.assertEqual((gpu.device, gpu.imgsz), ("cuda:0", 640))
        fp16 = lambda kw: kw.get("half") is True or kw.get("quantize") == 16            # newer ultralytics: quantize=16 (yolo.fp16_kwargs)
        self.assertTrue(fp16(gpu.m.calls[-1]))                                               # FP16 only on the GPU
        self.assertFalse(fp16(cpu.m.calls[-1]))
        self.assertEqual(gpu.detect(np.zeros((10, 10, 3), np.uint8), 0.3), [])


class ZoneTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", stage=4)
        self.zm = ZoneMap(self.cfg)

    def test_zone_from_pose_and_layout(self):
        H = self.cfg["_world"].H
        # internal y is up; the layout (display) has y down: start zone is the top-left 2 x 2 m
        z = self.zm.readout((1.0, H - 1.0, 0.0), 0.1)
        self.assertEqual(z["key"], "start")
        self.assertGreater(z["conf"], 0.95)
        self.assertEqual(self.zm.readout((4.0, 2.5, 0.0), 0.1)["key"], "obstacle")
        self.assertEqual(self.zm.readout((8.3, 2.5, 0.0), 0.1)["key"], "excavation")
        self.assertEqual(self.zm.readout((1.0, 0.7, 0.0), 0.1)["key"], "construction")
        z = self.zm.readout((1.0, 2.5, 0.0), 0.05)                                          # the strip between start and construction
        self.assertEqual(z["key"], "between")
        self.assertEqual(self.zm.readout((-0.8, 2.5, 0.0), 0.05)["key"], "outside")

    def test_confidence_drops_with_the_uncertainty_and_near_borders(self):
        H = self.cfg["_world"].H
        sure = self.zm.readout((4.0, 2.5, 0.0), 0.05)["conf"]
        unsure = self.zm.readout((4.0, 2.5, 0.0), 1.5)["conf"]
        self.assertGreater(sure, unsure)
        edge = self.zm.readout((2.0, H - 1.0, 0.0), 0.2)                                    # on the border start | obstacle
        self.assertAlmostEqual(edge["conf"], 0.5, delta=0.12)
        self.assertEqual({"start", "obstacle"}, set(list(edge["probs"])[:2]))

    def test_flips_move_the_zones(self):
        cfg = load_config(profile="webots", stage=4, overrides={"world": {"flip_h": True}})
        zm = ZoneMap(cfg)
        self.assertEqual(zm.readout((8.0, 4.0, 0.0), 0.1)["key"], "start")                  # mirrored left <-> right
        self.assertEqual(zm.readout((1.0, 2.5, 0.0), 0.1)["key"], "excavation")

    def test_zone_in_the_status_and_the_narrative(self):
        r = run_mission(4, secs=2, start=front_of_cfg(1, 2.5))
        st = r["core"].status
        self.assertIsNotNone(st["zone"])
        self.assertIn(st["zone"]["key"], ("start", "construction", "obstacle", "between"))
        self.assertIn("Position:", st["narrative"])
        self.assertIn("sure", st["narrative"])
        self.assertIn("plausibility", st)

    def test_narrative_context_sentences(self):
        s = narrate_context(dict(zone=dict(label="Obstacle zone", conf=0.87), plaus=dict(doubtful=True, reasons=["tag 1 is 1.20 m off"]),
                                 objects=[dict(label="person", x=1.5, y=0.0), dict(label="chair", x=3.0, y=1.0), dict(label="cup", x=0.9, y=-0.9),
                                          dict(label="far", x=9.0, y=0.0)]))
        self.assertIn("Obstacle zone (87 % sure)", s)
        self.assertIn("Pose doubtful: tag 1 is 1.20 m off", s)
        self.assertIn("person 1.5 m ahead", s)
        self.assertIn("cup 1.3 m 45 deg right", s)
        self.assertNotIn("far", s)                                                          # only the three closest
        self.assertEqual(narrate_context({}), "")


class PlausibilityTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", stage=4, overrides={"sim": {"obstacles": [], "craters": []}})
        self.cam = CameraModel.from_config(self.cfg)
        self.m = self.cfg["markers"][1]

    def obs_for(self, pose, marker, dx=0.0, dy=0.0):
        from autonomy.types import TagObs
        c, s = math.cos(pose[2]), math.sin(pose[2])
        ex, ey = marker["x"] - pose[0], marker["y"] - pose[1]
        p = (c * ex + s * ey + dx, -s * ex + c * ey + dy)
        return TagObs(id=1, t=0.0, p_robot=p, normal_heading=0.0, range_m=math.hypot(*p), bearing=math.atan2(p[1], p[0]), quality=40.0, err=1e-3)

    def test_tag_where_the_map_says_is_fine_and_a_displaced_tag_is_doubtful(self):
        pc = PoseCheck(self.cfg)
        pose = (self.m["x"] + 2.0 * math.cos(self.m["normal_yaw"]), self.m["y"] + 2.0 * math.sin(self.m["normal_yaw"]), self.m["normal_yaw"] + math.pi)
        e, g = pc.tag_seen(1.0, self.obs_for(pose, self.m), self.m, pose, 0.1)
        self.assertLess(e, 0.01)
        st = pc.status(1.0, pose, 0.1, self.cam, self.cfg["markers"], {1})
        self.assertFalse(st["doubtful"])
        e, g = pc.tag_seen(2.0, self.obs_for(pose, self.m, dy=1.5), self.m, pose, 0.1)      # the tag appears 1.5 m to the side of where the pose says
        self.assertGreater(e, g)
        st = pc.status(2.0, pose, 0.1, self.cam, self.cfg["markers"], {1})
        self.assertTrue(st["doubtful"])
        self.assertIn("tag 1", st["reasons"][0])
        self.assertFalse(pc.status(12.0, pose, 0.1, self.cam, self.cfg["markers"], {1})["doubtful"])     # the warning expires

    def test_expected_tag_never_seen_is_reported_after_a_while(self):
        pc = PoseCheck(self.cfg)
        pose = (self.m["x"] + 2.0 * math.cos(self.m["normal_yaw"]), self.m["y"] + 2.0 * math.sin(self.m["normal_yaw"]), self.m["normal_yaw"] + math.pi)
        self.assertEqual(pc.expected_tags(pose, self.cam, self.cfg["markers"]), [1])
        away = (pose[0], pose[1], pose[2] + math.pi)                                         # looking the other way: not expected
        self.assertEqual(pc.expected_tags(away, self.cam, self.cfg["markers"]), [])
        st = None
        for k in range(12):
            st = pc.status(float(k), pose, 0.1, self.cam, self.cfg["markers"], set())
        self.assertTrue(st["doubtful"])
        self.assertIn("should be in view", st["reasons"][0])
        st = pc.status(13.0, pose, 0.1, self.cam, self.cfg["markers"], {1})                  # seen again: fine
        self.assertFalse(st["doubtful"])

    def test_lidar_walls_agree_with_the_true_pose_and_not_with_a_wrong_one(self):
        sim = KinSim(self.cfg, start=dict(x=4.0, y=2.0, yaw=0.4))
        scan = sim.lidar_scan()
        good = PoseCheck(self.cfg)
        for k in range(5):
            good.lidar(float(k), scan.xy, (4.0, 2.0, 0.4), 0.1)
        self.assertGreater(good.lidar_score, 0.9)
        bad = PoseCheck(self.cfg)
        for k in range(8):
            bad.lidar(float(k) * 0.5, scan.xy, (6.5, 3.8, 0.4 + 1.2), 0.1)                  # a pose 3 m away and turned 70 deg
        self.assertLess(bad.lidar_score, 0.45)
        st = bad.status(4.0, (6.5, 3.8, 1.6), 0.1, self.cam, self.cfg["markers"], set())
        self.assertTrue(st["doubtful"])
        self.assertIn("LiDAR", st["reasons"][0])
        off = PoseCheck(load_config(profile="webots", stage=4, overrides={"plausibility": {"lidar_walls": False}}))
        off.lidar(0.0, scan.xy, (6.5, 3.8, 1.6), 0.1)
        self.assertIsNone(off.lidar_score)

    def test_wall_ranges(self):
        r = wall_ranges(1.0, 1.0, np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]), (0.0, 4.0, 0.0, 2.0))
        np.testing.assert_allclose(r, [3.0, 1.0, 1.0, 1.0], atol=1e-9)


def raw(tid, q, err, c=(100.0, 100.0), size=80.0):
    return _Raw(tid, np.eye(3), (0, 0, 2.0), c, q, err, size)


class MergeTests(unittest.TestCase):
    def test_best_margin_wins_and_agreement_counts_passes(self):
        m = merge_detections([("gray", [raw(1, 40.0, 1e-3)]), ("clahe", [raw(1, 55.0, 2e-3), raw(2, 30.0, 1e-3, (400, 300))]),
                              ("sharpen", []), ("morph", [raw(1, 30.0, 3e-3)])])
        self.assertEqual(m[1].passes[0], "clahe")
        self.assertEqual(set(m[1].passes), {"clahe", "gray", "morph"})
        self.assertEqual(len(m[1].passes), 3)                                               # confidence = passes agreeing
        self.assertEqual(m[2].passes, ("clahe",))                                           # a tag found by ONE pass still counts
        self.assertEqual(set(m), {1, 2})

    def test_lowest_pose_error_wins_within_ten_percent_of_the_margin(self):
        m = merge_detections([("gray", [raw(1, 50.0, 4e-3)]), ("morph", [raw(1, 47.0, 1e-3)]), ("gamma", [raw(1, 30.0, 1e-4)])])
        self.assertEqual(m[1].passes[0], "morph")                                           # 47 >= 0.9 * 50 and a clearly smaller error; gamma is too weak
        self.assertEqual(set(m[1].passes), {"morph", "gray", "gamma"})

    def test_same_id_at_a_different_place_does_not_agree(self):
        m = merge_detections([("gray", [raw(1, 50.0, 1e-3, (100, 100))]), ("clahe", [raw(1, 45.0, 2e-3, (600, 400))])])
        self.assertEqual(m[1].passes, ("gray",))

    def test_empty(self):
        self.assertEqual(merge_detections([("gray", []), ("clahe", [])]), {})


class MultiPassDetectorTests(unittest.TestCase):
    def frame(self, cfg, dist=3.0, ang=0.2):
        m = cfg["markers"][1]
        x = m["x"] + math.cos(m["normal_yaw"] + ang) * dist
        y = m["y"] + math.sin(m["normal_yaw"] + ang) * dist
        sim = KinSim(cfg, start=dict(x=x, y=y, yaw=math.atan2(m["y"] - y, m["x"] - x) + 0.05))
        return sim, sim.render_camera()

    def test_every_pass_image_is_a_valid_gray_image(self):
        g = np.random.default_rng(0).integers(0, 255, (120, 160), dtype=np.uint8)
        for n in ("gray", "clahe", "sharpen", "morph", "gamma", "bright", "dark", "adaptive"):
            o = _pass_image(g, n)
            self.assertEqual((o.shape, o.dtype), (g.shape, np.uint8), n)

    def test_all_passes_in_parallel_find_the_tag_and_count_agreement(self):
        cfg = load_config(profile="webots", stage=1, overrides={"vision": {"pass_mode": "all"}})
        sim, img = self.frame(cfg)
        det = TagDetector(cfg, sim.cam)
        try:
            self.assertTrue(det.multi)
            obs = [o for o in det.observe(img, 0.0) if o.id == 1]
            self.assertTrue(obs, "tag not found by the multi-pass search")
            self.assertGreaterEqual(obs[0].agree, 2)                                        # several passes agree on a clean frame
            rep = det.pass_report()
            self.assertEqual(rep["mode"], "all")
            self.assertEqual([p["name"] for p in rep["passes"]], det.pass_list())
            self.assertTrue(all(p["frames"] >= 1 for p in rep["passes"]))                   # per-pass hit counts for the dashboard
            self.assertGreaterEqual(sum(p["hits"] for p in rep["passes"]), 2)
            self.assertGreaterEqual(sum(p["wins"] for p in rep["passes"]), 1)
            self.assertTrue(any(n.startswith("tagpass") for n in {t.name.rsplit("_", 1)[0] for t in __import__("threading").enumerate()}))
            single = TagDetector(load_config(profile="webots", stage=1), sim.cam).observe(img, 0.0)
            s1 = [o for o in single if o.id == 1][0]
            self.assertAlmostEqual(obs[0].range_m, s1.range_m, delta=0.1)                   # the merge does not change the measurement
        finally:
            det.close()

    def test_roi_tracking_still_works_in_all_mode(self):
        cfg = load_config(profile="webots", stage=1, overrides={"vision": {"pass_mode": "all", "full_every_n": 5}})
        sim, img = self.frame(cfg)
        det = TagDetector(cfg, sim.cam)
        try:
            for k in range(4):
                obs = [o for o in det.observe(img, 0.1 * k, want_id=1) if o.id == 1]
                self.assertTrue(obs, f"lost the tag at frame {k}")
            self.assertEqual(det.last_pass[:3] in ("gra", "cla", "sha", "mor", "gam", "all", "tra"), True)
            self.assertIn("track", det.prof)                                                # later frames search only the crop around the tag
        finally:
            det.close()

    def test_switching_the_mode_live_and_pass_list(self):
        cfg = load_config(profile="webots", stage=1)
        sim, img = self.frame(cfg)
        det = TagDetector(cfg, sim.cam)
        try:
            self.assertFalse(det.multi)
            self.assertEqual(det.pass_report()["mode"], "fallback")
            cfg["vision"]["pass_mode"] = "all"
            cfg["vision"]["passes"] = ["clahe", "bogus", "gamma"]
            self.assertEqual(det.pass_list(), ["gray", "clahe", "gamma"])                   # gray always first, unknown names dropped
            self.assertTrue([o for o in det.observe(img, 0.0) if o.id == 1])
            cfg["vision"]["pass_mode"] = "fallback"
            self.assertFalse(det.multi)
        finally:
            det.close()


class CoreEndToEndTests(unittest.TestCase):
    def test_mock_models_through_the_whole_core(self):
        """submit -> thread -> poll -> moved to now -> ObstacleMap + safety corridor + narrative + status, with fake weights."""
        made = {}

        class Fake(FakeBackend):
            def __init__(self, spec):
                cfgm = load_config(profile="webots", stage=4)
                cam = CameraModel.from_config(cfgm)
                out = [("person", 0.9, box_at(cfgm, cam, 1.6, 0.0))] if spec.name == "objects" else []
                super().__init__(spec, out)
                made[spec.name] = self
        with mock.patch.object(ymod, "_have_ultralytics", lambda: True), mock.patch.object(ymod, "UltralyticsBackend", Fake):
            r = run_mission(4, secs=8, start=front_of_cfg(1, 2.5), overrides={"yolo": {"enabled": True, "backend": "ultralytics"}},
                            hook=lambda i, t, cfg, io, core, cmd: time.sleep(0.004), stop_when=lambda c, io: False)
        core = r["core"]
        try:
            st = core.status
            self.assertNotIn("error", st)
            models = {m["name"]: m for m in st["yolo"]["models"]}
            self.assertEqual(models["objects"]["state"], "ok")
            self.assertGreater(models["objects"]["frames"], 3)
            people = [i for i in core.obstacles.items if i.get("label") == "person"]
            self.assertTrue(people, "the person was not put on the obstacle map")
            self.assertTrue(people[0]["dyn"])
            self.assertIn("yolo:objects", core.safety.extra)                                # its own safety-corridor source
            self.assertTrue(st["yolo"]["seen"])
            self.assertIn("Camera sees: person", st["narrative"])
            self.assertTrue(any("camera sees: person" in e for e in core.events + [h[2] for h in core.narr_hist]))
            from types import SimpleNamespace
            from autonomy.dashboard import camera_jpeg, render_camera
            app = SimpleNamespace(core=core, cfg=r["core"].cfg, cam_overlay=False)
            img = render_camera(app)                                                        # boxes + labels of every model, no exception
            self.assertEqual(img.ndim, 3)
            n0 = id(camera_jpeg(app))
            self.assertEqual(id(camera_jpeg(app)), n0)                                      # cached: drawn at most overlay_hz times a second
        finally:
            core.close()


class CameraViewTests(unittest.TestCase):
    def test_labels_and_recent_detections(self):
        from autonomy.dashboard import det_label
        self.assertEqual(det_label(Detection("crater", 0.81, (0, 0, 1, 1), "0", "pothole")), "crater (pothole) 0.81")
        self.assertEqual(det_label(Detection("obstacle", 0.5, (0, 0, 1, 1), "person", "objects")), "person 0.50")
        self.assertEqual(det_label(Detection("rock", 0.9, (0, 0, 1, 1))), "rock 0.90")
        cfg = hw_cfg()
        cam = CameraModel.from_config(cfg)
        ym = YoloManager(cfg, cam, backend_factory=lambda s: FakeBackend(s, [("person", 0.9, box_at(cfg, cam, 2.0, 0.0))]), inline=True)
        ym.submit(np.zeros((720, 1280, 3), np.uint8), 10.0, (0, 0, 0))
        while ym.poll():
            pass
        self.assertTrue(ym.recent_dets(10.5))
        self.assertEqual(ym.recent_dets(20.0), [])


class SimBackendUnchangedTests(unittest.TestCase):
    def test_sim_backend_runs_only_the_simulated_detector(self):
        cfg = load_config(profile="webots", stage=5, overrides={"yolo": {"enabled": True}, "sim": {"obstacles": [], "craters": []}})
        ym = YoloManager(cfg, KinSim(cfg).cam)
        self.assertEqual(ym.kind, "sim")
        self.assertEqual(list(ym.runners), ["rocks"])                                       # the shipped pothole / COCO models never run in the simulator
        self.assertEqual(ym.models_status()[0]["device"], "sim")
        self.assertEqual(ym.problems(), [])


class CutBoxTests(unittest.TestCase):
    def test_a_box_cut_by_the_image_bottom_is_not_placed_at_the_edge_floor(self):
        """Camera tilted up 10 deg at 0.366 m: the nearest visible floor is ~2.9 m. A person 1 m away (feet cut off)
        must come out near, not at 2.9 m (found with tools/vision_accuracy.py)."""
        from autonomy.vision import CameraModel
        cfg = load_config(profile="hardware", stage=1)
        cfg["camera"].update(z_m=0.366, pitch_deg=-10.0, x_m=0.2, y_m=0.0)
        cam = CameraModel(1280, 720, 1108.0, 1108.0, 640.0, 360.0)
        pr = ymod.GroundProjector(cfg, cam)
        w = 1108.0 * 0.5 / 1.0                                   # a 0.5 m wide person 1 m from the camera
        det = Detection("obstacle", 0.9, (640 - w / 2, 100, 640 + w / 2, 720))
        x, y, r = pr.project_disc(det, cfg["yolo"]["nominal_r"])
        self.assertTrue(det.cut)
        self.assertLess(x, 1.6)
        self.assertAlmostEqual(y, 0.0, delta=0.05)
        far = Detection("obstacle", 0.9, (600, 200, 640, 400))  # bottom in view: the old floor projection
        pr.project_disc(far, cfg["yolo"]["nominal_r"])
        self.assertFalse(far.cut)


if __name__ == "__main__":
    unittest.main()
