"""Record a simulated run, replay it through a fresh core: same commands and poses (the simulator runs the vision inline, so a replay
is deterministic), the replay adapter, and a changed setting that makes the replay differ.   python -m unittest tests.test_record_replay -v"""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from adapters.replay_io import ReplayIO  # noqa: E402
from autonomy.recorder import RecordingReader, list_recordings  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tools.replay import replay  # noqa: E402


class RecordReplayTests(IsolatedTest):
    @classmethod
    def setUpClass(cls):
        tests.reset_config_dir()
        cls.rec_dir = tempfile.mkdtemp(prefix="rec_")
        sa = SimApp(stage=4, speed=1e9)
        sa.app.rec_dir = cls.rec_dir
        st = sa.app.record(True)
        assert st["active"]
        sa.app.command("start")
        for _ in range(400):                                    # 20 s of simulated driving, ticked here (not the background loop)
            sa.io.advance(sa.dt)
            sa.app.tick()
        cls.status = sa.app.record(False)
        cls.path = cls.status["path"]
        sa.app.core.close()
        sa.app.logger.close()

    def test_recording_has_every_tick_and_images(self):
        self.assertEqual(self.status["ticks"], 400)
        self.assertEqual(self.status["dropped"], 0)
        self.assertGreater(self.status["images"], 50)
        rd = RecordingReader(self.path)
        self.assertEqual(rd.meta["profile"], "webots")
        frames = list(rd)
        self.assertEqual(len(frames), 400)
        fr, rec = frames[-1]
        self.assertIsNotNone(fr.image)
        self.assertEqual(fr.image.ndim, 3)
        self.assertIsNotNone(fr.truth)
        self.assertIn("v", rec["cmd"])
        self.assertEqual([r["name"] for r in list_recordings(self.rec_dir)], [os.path.basename(self.path)])

    def test_replay_reproduces_the_run(self):
        out = replay(self.path, log_dir=tempfile.mkdtemp(), quiet=True)
        self.assertEqual(out["ticks"], 400)
        # JPEG images (quality 80) are not bit-identical to the rendered ones: the tag corners move by a fraction of a pixel
        self.assertLess(out["rms_pose_m"], 0.05, out)
        self.assertLess(out["rms_dv"], 0.05, out)
        self.assertLess(out["node_differs_pct"], 10.0, out)

    def test_a_changed_setting_changes_the_replay(self):
        out = replay(self.path, sets={"approach": {"v_max_mps": 0.08}}, log_dir=tempfile.mkdtemp(), quiet=True)
        self.assertGreater(out["rms_dv"], 0.02, out)
        self.assertIsNotNone(out["first_cmd_divergence"])

    def test_replay_adapter_serves_the_frames_and_holds_still_at_the_end(self):
        io = ReplayIO(self.path, realtime=False)
        n = 0
        while not io.ended:
            fr = io.read_frame()
            n += 1
            if n > 1000:
                break
        self.assertEqual(io.n, 400)
        self.assertTrue(fr.manual)
        self.assertTrue(io.health()["problems"])


if __name__ == "__main__":
    unittest.main()
