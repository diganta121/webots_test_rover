"""ros/guard.py: E-STOP latch, hands-free lock, link loss, declarations. Runs without ROS."""
import unittest

from ros import guard as G
from ros import messages as M


def cmd(name, **kw):
    return dict(cmd=name, seq=None, **kw)


class Base(unittest.TestCase):
    def setUp(self):
        self.g = G.CommandGuard(link_timeout_s=1.5)

    def live(self, t=0.0):
        self.g.heartbeat(t)
        self.g.poll(t)


class LinkTests(Base):
    def test_no_heartbeat_means_no_link(self):
        self.assertFalse(self.g.link_ok(0.0))

    def test_link_ok_then_lost(self):
        self.live(0.0)
        self.assertTrue(self.g.link_ok(1.0))
        self.assertFalse(self.g.link_ok(1.6))

    def test_loss_cancels_drive_once_and_is_recorded(self):
        self.live(0.0)
        self.assertEqual(self.g.poll(1.0), [])
        self.assertEqual(self.g.poll(2.0), [G.ACT_CANCEL_DRIVE])
        self.assertEqual(self.g.poll(3.0), [])                      # only on the transition
        kinds = [r["kind"] for r in self.g.drain_declarations()]
        self.assertEqual(kinds, ["link_lost"])

    def test_restore_is_recorded(self):
        self.live(0.0)
        self.g.poll(5.0)
        self.live(6.0)
        self.assertEqual([r["kind"] for r in self.g.drain_declarations()], ["link_lost", "link_restored"])

    def test_drive_and_start_refused_without_link(self):
        for name in (M.CMD_DRIVE, M.CMD_START, M.CMD_RETRY, M.CMD_ATTEMPT_START):
            d = self.g.evaluate(cmd(name, v=0.1, w=0, sec=0.4), 0.0)
            self.assertFalse(d.accepted, name)
        self.assertFalse(self.g.attempt_active)

    def test_stop_and_estop_work_without_link(self):
        self.assertTrue(self.g.evaluate(cmd(M.CMD_STOP), 0.0).accepted)
        self.assertTrue(self.g.evaluate(cmd(M.CMD_ESTOP), 0.0).accepted)

    def test_link_loss_keeps_an_autonomy_attempt_running_by_default(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        acts = self.g.poll(5.0, "GOTO")
        self.assertNotIn(G.ACT_STOP, acts)
        self.assertTrue(self.g.attempt_active)

    def test_link_loss_stops_the_mission_when_configured(self):
        g = G.CommandGuard(1.5, stop_mission_on_link_loss=True)
        g.heartbeat(0.0)
        g.poll(0.0)
        g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        acts = g.poll(5.0)
        self.assertIn(G.ACT_STOP, acts)
        self.assertFalse(g.attempt_active)


class EstopTests(Base):
    def test_estop_latches_and_blocks_everything_else(self):
        self.live(0.0)
        d = self.g.evaluate(cmd(M.CMD_ESTOP), 0.0)
        self.assertEqual(d.actions, [G.ACT_ESTOP, G.ACT_CANCEL_DRIVE])
        for name in (M.CMD_START, M.CMD_DRIVE, M.CMD_RETRY, M.CMD_STOP, M.CMD_ATTEMPT_START, M.CMD_RECORD):
            self.assertFalse(self.g.evaluate(cmd(name, v=0.1, w=0, sec=0.4), 0.1).accepted, name)

    def test_estop_is_idempotent(self):
        self.g.evaluate(cmd(M.CMD_ESTOP), 0.0)
        self.assertTrue(self.g.evaluate(cmd(M.CMD_ESTOP), 0.1).accepted)
        self.assertTrue(self.g.estop_latched)

    def test_release_needs_confirm_and_link(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ESTOP), 0.0)
        self.assertFalse(self.g.evaluate(cmd(M.CMD_CLEAR_ESTOP, confirm=False), 0.1).accepted)
        self.assertTrue(self.g.estop_latched)
        self.assertFalse(self.g.evaluate(cmd(M.CMD_CLEAR_ESTOP, confirm=True), 9.0).accepted)      # link stale at t = 9
        self.assertTrue(self.g.estop_latched)
        self.g.heartbeat(9.0)
        d = self.g.evaluate(cmd(M.CMD_CLEAR_ESTOP, confirm=True), 9.0)
        self.assertTrue(d.accepted)
        self.assertEqual(d.actions, [G.ACT_CLEAR_ESTOP])
        self.assertFalse(self.g.estop_latched)

    def test_release_when_not_latched_is_refused(self):
        self.live(0.0)
        self.assertFalse(self.g.evaluate(cmd(M.CMD_CLEAR_ESTOP, confirm=True), 0.0).accepted)

    def test_after_release_commands_work_again(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ESTOP), 0.0)
        self.g.evaluate(cmd(M.CMD_CLEAR_ESTOP, confirm=True), 0.1)
        self.assertTrue(self.g.evaluate(cmd(M.CMD_START), 0.2).accepted)

    def test_estop_ends_an_attempt(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        self.g.evaluate(cmd(M.CMD_ESTOP), 4.0)
        self.assertFalse(self.g.attempt_active)
        recs = self.g.drain_declarations()
        self.assertEqual([r["kind"] for r in recs], ["attempt_start", "estop", "attempt_end"])
        self.assertEqual(recs[-1]["detail"], "estop")
        self.assertEqual(recs[-1]["duration_s"], 4.0)


class HandsFreeTests(Base):
    def test_attempt_locks_the_controls(self):
        self.live(0.0)
        d = self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        self.assertEqual(d.actions, [G.ACT_START])
        for name in (M.CMD_DRIVE, M.CMD_START, M.CMD_RETRY, M.CMD_ATTEMPT_START):
            d = self.g.evaluate(cmd(name, v=0.1, w=0, sec=0.4), 0.5)
            self.assertFalse(d.accepted, name)
            self.assertIn("hands-free" if name != M.CMD_ATTEMPT_START else "already", d.reason)

    def test_stop_ends_the_attempt(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        d = self.g.evaluate(cmd(M.CMD_STOP), 2.0)
        self.assertTrue(d.accepted)
        self.assertFalse(self.g.attempt_active)
        self.assertEqual(self.g.drain_declarations()[-1]["detail"], "operator_stop")

    def test_declared_end_needs_an_attempt(self):
        self.live(0.0)
        self.assertFalse(self.g.evaluate(cmd(M.CMD_ATTEMPT_END), 0.0).accepted)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        self.assertTrue(self.g.evaluate(cmd(M.CMD_ATTEMPT_END), 1.0).accepted)
        self.assertFalse(self.g.attempt_active)

    def test_attempt_end_does_not_stop_the_mission(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        d = self.g.evaluate(cmd(M.CMD_ATTEMPT_END), 1.0)
        self.assertEqual(d.actions, [])

    def test_mission_done_ends_the_attempt_only_after_it_was_seen_running(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        self.g.heartbeat(0.1)
        self.g.poll(0.1, "STOPPED")                       # the start has not reached the mission yet: no false end
        self.assertTrue(self.g.attempt_active)
        self.g.heartbeat(0.2)
        self.g.poll(0.2, "GOTO")
        self.g.heartbeat(5.0)
        self.g.poll(5.0, "DONE")
        self.assertFalse(self.g.attempt_active)
        self.assertEqual(self.g.drain_declarations()[-1]["detail"], "mission_done")

    def test_fault_and_manual_takeover_end_the_attempt(self):
        for end in ("FAULT", "MANUAL"):
            g = G.CommandGuard()
            g.heartbeat(0.0)
            g.poll(0.0)
            g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
            g.poll(0.1, "GOTO")
            g.heartbeat(1.0)
            g.poll(1.0, end)
            self.assertFalse(g.attempt_active, end)

    def test_record_is_not_a_control_input(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        self.assertTrue(self.g.evaluate(cmd(M.CMD_RECORD, on=True), 0.5).accepted)

    def test_declarations_are_drained_once(self):
        self.live(0.0)
        self.g.evaluate(cmd(M.CMD_ATTEMPT_START), 0.0)
        self.assertEqual(len(self.g.drain_declarations()), 1)
        self.assertEqual(self.g.drain_declarations(), [])
        self.assertEqual(len(self.g.history), 1)                  # the GUI view keeps them


class NormalDriveTests(Base):
    def test_start_stop_drive_with_a_live_link(self):
        self.live(0.0)
        self.assertEqual(self.g.evaluate(cmd(M.CMD_START), 0.0).actions, [G.ACT_START])
        self.assertEqual(self.g.evaluate(cmd(M.CMD_DRIVE, v=0.1, w=0, sec=0.4), 0.0).actions, [G.ACT_DRIVE])
        self.assertEqual(self.g.evaluate(cmd(M.CMD_STOP), 0.0).actions, [G.ACT_STOP, G.ACT_CANCEL_DRIVE])

    def test_state_snapshot(self):
        self.live(1.0)
        s = self.g.state(1.5)
        self.assertTrue(s["link_ok"])
        self.assertEqual(s["link_age_s"], 0.5)
        self.assertFalse(s["estop_latched"])
        self.assertIsNone(G.CommandGuard().state(0.0)["link_age_s"])


if __name__ == "__main__":
    unittest.main()
