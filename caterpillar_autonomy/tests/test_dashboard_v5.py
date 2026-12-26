"""A1 / A2: what the rover is doing and sending (ESP traffic tap, command chain, narrative) and the timing signals.
python -m unittest tests.test_dashboard_v5 -v"""
import json
import os
import socket
import sys
import time
import unittest
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.app import flatten_status
from autonomy.linetap import LineTap
from autonomy.narrate import narrate
from tests.apprun import SimApp
from tests.harness import front_of_cfg


class LineTapTests(unittest.TestCase):
    def test_repeats_collapse_even_with_changing_sequence_numbers(self):
        t = LineTap("m", 200)
        for i in range(1, 38):
            t.tx(f"DRIVE,{i},0,0")
            t.rx(f"ACK,DRIVE,{i},0,0")
        s = t.snapshot()
        tx = [e for e in s["lines"] if e["dir"] == "TX"]
        self.assertEqual(len(tx), 1)
        self.assertEqual(tx[0]["n"], 37)
        self.assertEqual(len([e for e in s["lines"] if e["dir"] == "RX"]), 1)
        self.assertEqual(s["seq_tx"], 37)
        self.assertEqual(s["seq_ack"], 37)
        t.tx("DRIVE,38,90,90")
        self.assertEqual(len([e for e in t.snapshot()["lines"] if e["dir"] == "TX"]), 2)

    def test_data_lines_are_counted_but_not_stored_and_status_lines_are_kept(self):
        t = LineTap("s", 200, data_prefixes=("P,", "SCAN,", "IMU,"))
        for i in range(500):
            t.rx(f"P,1,{i},1000,40")
            t.rx(f"IMU,{i},1,0,0,0")
        t.rx("STATUS,boot ok")
        t.rx("NACK,IMU_SAVE,busy")
        s = t.snapshot()
        self.assertEqual([e["text"] for e in s["lines"]], ["STATUS,boot ok", "NACK,IMU_SAVE,busy"])
        self.assertEqual(s["data"]["P"], 500)
        self.assertEqual(s["data"]["IMU"], 500)

    def test_o1_per_line_and_bounded(self):
        t = LineTap("s", 200, data_prefixes=("P,",))
        t0 = time.perf_counter()
        for i in range(60000):
            t.rx(f"P,1,{i},1000,40")
        data_us = (time.perf_counter() - t0) / 60000 * 1e6
        t0 = time.perf_counter()
        for i in range(60000):
            t.tx(f"X{i % 7},{i}")                                           # all different lines: nothing collapses
        line_us = (time.perf_counter() - t0) / 60000 * 1e6
        self.assertLess(data_us, 30.0, data_us)                              # the sensor reader handles ~3000 lines/s
        self.assertLess(line_us, 60.0, line_us)
        self.assertLessEqual(len(t.lines), 200)

    def test_since_returns_only_changes_and_reset_after_reconnect(self):
        t = LineTap("m", 200)
        t.tx("HELLO,1")
        v = t.snapshot()["ver"]
        t.tx("DRIVE,1,5,5")
        s = t.snapshot(v)
        self.assertEqual([e["text"] for e in s["lines"]], ["DRIVE,1,5,5"])
        t2 = LineTap("m", 200)                                               # a new link: the client's old version is bigger than ours
        self.assertTrue(t2.snapshot(10 ** 6)["reset"])

    def test_hardware_link_records_both_directions(self):
        from tests.fakes import FakeMotorLink
        from adapters.hardware import MotorEsp32
        from autonomy.config import load_config
        link = FakeMotorLink().start()
        m = MotorEsp32(link, load_config(profile="hardware", stage=1))
        try:
            self.assertTrue(m.handshake(1.5))
            m.set_pwm(90, 90)
            time.sleep(0.5)
            s = link.tap.snapshot()
            txt = [e["text"] for e in s["lines"]]
            self.assertTrue(any(x.startswith("HELLO") for x in txt), txt)
            self.assertTrue(any(x.startswith("DRIVE,") for x in txt), txt)
            self.assertTrue(any(x.startswith("ACK,DRIVE") for x in txt), txt)
            self.assertTrue(any(x.startswith("RC,") for x in txt), txt)
            self.assertGreater(s["seq_ack"], 0)
            self.assertLess(s["ack_age"], 1.0)
        finally:
            m._run = False
            link.close()


class NarrativeTests(unittest.TestCase):
    def base(self, **kw):
        n = dict(estop=False, manual=False, ch5=None, link=True, mission="GOTO", reason="", step=1, steps=4, step_desc="go to tag 1", target=1,
                 target_desc="tag 1 (dump zone)", nav_mode="VISUAL", nav_info=dict(d=1.2, beta=12.0, src="vision", age=0.0),
                 tags=[dict(id=1, range=2.3, bearing=12.0)], search={}, safety=dict(limit="", clearance=None), v=0.1, w=0.0)
        n.update(kw)
        return n

    def test_approach(self):
        txt, key = narrate(self.base())
        self.assertIn("Mission step 2/4", txt)
        self.assertIn("tag 1 (dump zone)", txt)
        self.assertIn("Tag in view at 2.3 m, 12 deg left", txt)
        self.assertEqual(key, "visual")

    def test_search_sweep_with_the_next_plan(self):
        sr = dict(spin_deg=410, spin_cap=720, dir=1.0, recoveries=1, max_recoveries=12, sightings=4,
                  goal=dict(why="vantage point of the remembered tag 1", x=3.1, y=2.0, dist=1.8))
        txt, key = narrate(self.base(nav_mode="SEARCH_SWEEP", tags=[], search=sr))
        self.assertIn("Searching for tag 1: sweeping CCW, 410 of 720 deg used at this spot", txt)
        self.assertIn("Next if not found: vantage point of the remembered tag 1 at (3.1, 2.0), 1.8 m away (tag remembered from 4 sightings)", txt)
        self.assertEqual(key, "search:sweepCCW")

    def test_safety_manual_estop_fault_not_found(self):
        txt, _ = narrate(self.base(v=0.0, safety=dict(limit="obstacle ahead", clearance=0.35)))
        self.assertIn("Stopped by safety: obstacle ahead at 0.35 m", txt)
        txt, key = narrate(self.base(manual=True, ch5=1720))
        self.assertEqual((txt.startswith("Manual control (CH5 = 1720)"), key), (True, "manual"))
        self.assertIn("Emergency stop", narrate(self.base(estop=True))[0])
        self.assertIn("Fault: wheel stalled", narrate(self.base(mission="FAULT", reason="wheel stalled"))[0])
        txt, _ = narrate(self.base(nav_mode="NOT_FOUND", search=dict(recoveries=6)))
        self.assertIn("Not found after 6 recoveries", txt)

    def test_key_changes_with_the_situation_not_with_numbers(self):
        a = narrate(self.base(tags=[dict(id=1, range=2.3, bearing=12.0)]))
        b = narrate(self.base(tags=[dict(id=1, range=2.1, bearing=9.0)]))
        self.assertNotEqual(a[0], b[0])
        self.assertEqual(a[1], b[1])


class LiveTests(IsolatedTest):
    def test_status_chain_narrative_timing_and_signals(self):
        sa = SimApp(stage=4, speed=20, start=front_of_cfg(1, 3.0)).start()
        try:
            sa.app.command("start")
            sa.wait_sim(6.0)
            st = sa.core.status
            for k in ("nav", "safety", "ramps", "mixer", "line"):
                self.assertIn(k, st["chain"], st["chain"])
            self.assertTrue(st["chain"]["simulated"])
            self.assertTrue(st["chain"]["line"].startswith(("DRIVE,", "STOP,")), st["chain"]["line"])
            self.assertTrue(st["narrative"])
            self.assertTrue(sa.core.narr_hist)
            sig = flatten_status(st, sa.app.health)
            for k in ("time.total_ms", "time.tick_ms", "time.loop_hz", "time.overruns", "time.odometry_ms", "time.filter_ms", "time.tags_ms",
                      "time.vision_poll_ms", "time.nav_ms", "time.safety_ms", "vision.worker_ms", "vision.worker_hz", "vision.dropped",
                      "camera.fps_actual", "camera.age_ms"):
                self.assertIn(k, sig, sorted(sig))
            tab = st["timing_table"]
            for sec in ("imu", "odometry", "filter", "vision_poll", "tags", "nav", "safety", "total"):
                self.assertIn(sec, tab)
                self.assertLessEqual(tab[sec]["p50"], tab[sec]["p95"])
            names = sa.app.series.names()
            self.assertIn("time.total_ms", names)
        finally:
            sa.stop()

    def test_snapshot_before_the_first_tick_has_what_the_page_draws(self):
        """Under ROS the page is up before the first state: without `features` app.js threw and the page said "dashboard offline"."""
        sa = SimApp(stage=4)
        try:
            sa.core.status = {}
            st = sa.app.snapshot()
            self.assertTrue(st["waiting"])
            self.assertIn("camera", st["features"])
            self.assertEqual(st["stage"], 4)
            self.assertEqual(st["steps"], len(sa.core.mission.plan))
        finally:
            sa.stop()

    def test_http_endpoints(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=4, speed=10, overrides={"dashboard": {"enabled": True, "port": port}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"
        get = lambda p: urllib.request.urlopen(base + p, timeout=10).read()
        try:
            sa.wait_sim(2.0)
            tr = json.loads(get("/api/traffic"))
            self.assertTrue(tr["simulated"])
            self.assertTrue(tr["motor"]["lines"])
            v = tr["motor"]["ver"]
            tr2 = json.loads(get(f"/api/traffic?since_motor={v}"))
            self.assertLessEqual(len(tr2["motor"]["lines"]), len(tr["motor"]["lines"]) + 5)
            self.assertIn(b"TX", get("/api/traffic.txt?which=motor"))
            st = json.loads(get("/api/state"))
            for k in ("narrative", "chain", "timing_table", "watchdog", "control_hz", "hz_choices"):
                self.assertIn(k, st)
            js = get("/app.js")
            for k in (b"renderNarr", b"renderChain", b"tapLoop", b"Behaviour"):
                self.assertIn(k, js)
            self.assertIn(b'id="tab-beh"', get("/"))
        finally:
            sa.app.dashboard.stop()
            sa.stop()


if __name__ == "__main__":
    unittest.main()
