"""Digging with the 4-DOF arm: stand still, send the command, move about 0.5 m, stand still, send it again, go back (mission.zones.dig)."""
import math
import unittest


from autonomy.config import load_config
from autonomy.mission import ARM_DOWN, DONE, DUMP, GOTO, SETTLE, Mission
from autonomy.types import MechStatus
from tests import IsolatedTest


class _Nav:                                                    # a navigator that is always there already
    mode, target, kind, point, pwm_override, fault_reason, arrived_by = "ARRIVED", None, "point", None, None, "", "test"
    scan_override = False

    def begin(self, target, off, point=None, **k):
        self.target, self.point, self.mode = target, point, "ARRIVED"

    def step(self, c):
        return 0.0, 0.0

    def __getattr__(self, k):
        return None


class _Ctx:
    dt, ds, blocked, grid = 0.1, 0.0, False, None


def make(scoops=2, mech=True, **dig):
    d = dict(seed=5, scoops=scoops, hold_s=1.0, **dig)
    cfg = load_config(profile="webots", stage=6, overrides=dict(
        start_pose=dict(x=1.0, y=4.0, yaw=0.0, sigma_m=0.1, sigma_yaw=0.05),
        mission=dict(mode="cycle", cycles_total=2, zones=dict(enabled=True, excavation=dict(x_m=5.0, y_m=-1.5, tol_m=0.5), dump=dict(x_m=0.5, y_m=-1.0, tol_m=0.3), dig=d)),
        features=dict(mechanism=mech)))
    return cfg


class SpotDigTests(IsolatedTest):
    def run_mission(self, cfg, mech_on=True, nack=False):
        m = Mission(cfg, _Nav())
        pose = [1.0, 4.0]
        m.zone._pose = lambda: (pose[0], pose[1], 0.0)
        m.start(0.0)
        t, st, sent, states, spots = 0.0, MechStatus("idle"), [], [], []
        while m.running and t < 200:
            t += 0.1
            was = m.state
            if was == GOTO and isinstance(m.nav.target, str):
                w = cfg["waypoints"][m.nav.target[2:]]
                pose[:] = [w["x"], w["y"]]
            out = m.step(_Ctx(), st, False, t)
            if was == ARM_DOWN:
                self.assertEqual((out.v, out.w), (0.0, 0.0))      # the chassis stands still
            if out.mech_action:
                sent.append(out.mech_action)
                st = MechStatus("idle", out.mech_seq, out.mech_action, "UNKNOWN" if nack else "DONE")
            if m.state == ARM_DOWN and was != ARM_DOWN:
                spots.append(tuple(pose))
            if not states or states[-1] != m.state:
                states.append(m.state)
        return m, sent, states, spots

    def test_two_commands_then_dump(self):
        cfg = make()
        m, sent, states, spots = self.run_mission(cfg)
        self.assertEqual(m.state, DONE)
        self.assertEqual(sent, ["EXCAVATE", "EXCAVATE", "DUMP"] * 2)
        self.assertFalse({"EXC_ADVANCE", "EXC_RETREAT", "EXC_ARM_UP"} & set(states))
        self.assertEqual([s["scoops"] for s in m.zone.summary], [2, 2])
        for a, b in (spots[:2], spots[2:]):
            self.assertGreaterEqual(math.dist(a, b), 0.24)
            self.assertLessEqual(math.dist(a, b), 0.61)        # aimed 0.1 m further: the real rover stops that much short
        for s in spots:
            self.assertLessEqual(math.dist(s, (6.0, 2.5)), 0.46)      # inside the accepted 0.5 m with room for errors
        self.assertGreater(math.dist(spots[0], spots[2]), 0.01)      # another place every cycle

    def test_n_is_a_setting(self):
        self.assertEqual(self.run_mission(make(scoops=1))[1], ["EXCAVATE", "DUMP"] * 2)
        self.assertEqual(self.run_mission(make(scoops=4))[1], (["EXCAVATE"] * 4 + ["DUMP"]) * 2)

    def test_without_a_mechanism_it_stands_still_for_the_hold_time(self):
        m, sent, states, spots = self.run_mission(make(mech=False))
        self.assertEqual((m.state, sent, len(spots)), (DONE, [], 4))

    def test_the_move_ends_when_it_is_long_enough(self):
        m = Mission(make(), _Nav())
        pose = [6.0, 2.5]
        m.zone._pose = lambda: (pose[0], pose[1], 0.0)
        m.start(0.0)
        m.zone.looked = True
        m.idx = 1                                                # at the excavate step of cycle 1
        m._enter_step(0.0)
        m.zone.scoop_done(_Ctx())
        m._next(0.1)
        far, w = m.plan[m.idx]["move_m"], m.cfg["waypoints"][m.plan[m.idx]["target"][2:]]
        h = math.atan2(w["y"] - 2.5, w["x"] - 6.0)
        for i, (r, want) in enumerate(((0.5 * far, GOTO), (far, SETTLE))):
            pose[:] = [6.0 + r * math.cos(h), 2.5 + r * math.sin(h)]
            m.zone.tick(_Ctx(), 0.2 + 0.1 * i)
            self.assertEqual(m.state, want)

    def test_old_method_is_still_there(self):
        states = self.run_mission(make(method="advance"))[2]
        self.assertIn("EXC_ADVANCE", states)

    def test_next_spot_keeps_out_of_walls(self):
        m = Mission(make(), _Nav())
        m.zone._free = lambda x, y, h, rect, grid: 0.3 if math.cos(h) > 0 else 2.0      # a wall to the east
        for _ in range(50):
            x, y, _why = m.zone.next_spot(_Ctx(), (6.0, 2.5, 0.0), (5.8, 2.5), 0.6, 0.5)
            self.assertLessEqual(x, 6.001)


if __name__ == "__main__":
    unittest.main()
