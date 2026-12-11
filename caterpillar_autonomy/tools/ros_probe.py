#!/usr/bin/env python3
"""A scripted operator for the ROS stack: speaks to the brain exactly as ros/gui.py does (heartbeat + command topics) and checks the result
on the telemetry and the motor gate. Run it in WSL with the stack already up (scripts/rover.sh up ... --no-gui).

    python3 tools/ros_probe.py check                    # nothing moves before Start; drive pad; e-stop; link loss
    python3 tools/ros_probe.py mission --timeout 300    # press Start and wait for the mission to end
    python3 tools/ros_probe.py nav2 --timeout 300       # same for nav:=nav2 (mission_node drives the goals through Nav2)
    python3 tools/ros_probe.py kill --node imu_node     # drive, kill one node, time how long until the motor gate is at zero
    python3 tools/ros_probe.py rates                    # message rates of the main topics

THIS TOOL MOVES THE ROVER (simulator, or a real one with wheels raised / motor power off).
"""
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import rclpy                                                         # noqa: E402
from rclpy.node import Node                                          # noqa: E402
from rclpy.qos import qos_profile_sensor_data                        # noqa: E402
from std_msgs.msg import String                                      # noqa: E402

from caterpillar_interfaces.msg import GateStatus                    # noqa: E402
from ros import messages as M                                        # noqa: E402
from ros.rosutil import QOS                                          # noqa: E402


class Operator(Node):
    def __init__(self):
        super().__init__("ros_probe")
        ns = M.load_ros_config()["namespace"]
        self.cmd_pub = self.create_publisher(String, M.topic(ns, M.TOPIC_COMMAND), QOS["command"])
        self.hb_pub = self.create_publisher(String, M.topic(ns, M.TOPIC_HEARTBEAT), QOS["heartbeat"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_TELEMETRY), self._tel, QOS["telemetry"])
        self.create_subscription(String, M.topic(ns, M.TOPIC_ACK), self._ack, QOS["ack"])
        self.create_subscription(GateStatus, "/rover/gate", self._gate, 10)
        self.tel = None
        self.gate = None
        self.gate_n = 0
        self.acks = {}
        self.seq = 0
        self.heartbeat = True
        self._hb_t = 0.0

    def _tel(self, m):
        self.tel = json.loads(m.data)

    def _ack(self, m):
        a = json.loads(m.data)
        self.acks[a.get("seq")] = a

    def _gate(self, g):
        self.gate = g
        self.gate_n += 1

    def spin(self, seconds, until=None, drive=None):
        """Spin for `seconds` (or until `until()`), sending heartbeats, and drive pulses when drive=(v, w)."""
        t0 = time.monotonic()
        next_drive = 0.0
        while time.monotonic() - t0 < seconds:
            now = time.monotonic()
            if self.heartbeat and now - self._hb_t > 0.2:
                self._hb_t = now
                self.seq += 1
                self.hb_pub.publish(String(data=json.dumps(M.build_heartbeat(self.seq, time.time(), False))))
            if drive is not None and now >= next_drive:
                next_drive = now + 0.15
                self.send("drive", v=drive[0], w=drive[1])
            rclpy.spin_once(self, timeout_sec=0.02)
            if until is not None and until():
                return True
        return False

    def send(self, cmd, **extra):
        self.seq += 1
        self.cmd_pub.publish(String(data=json.dumps(dict(cmd=cmd, seq=self.seq, **extra))))
        return self.seq

    def ask(self, cmd, **extra):
        s = self.send(cmd, **extra)
        self.spin(3.0, until=lambda: s in self.acks)
        return self.acks.get(s) or dict(accepted=False, reason="no ack")

    def moving(self):
        return self.gate is not None and (abs(self.gate.v) > 0.005 or abs(self.gate.w) > 0.02)

    def ready(self, seconds=60.0):
        ok = self.spin(seconds, until=lambda: self.tel is not None and self.gate is not None and self.tel.get("t") is not None)
        if not ok:
            raise SystemExit(f"FAIL  stack not ready after {seconds:.0f} s (telemetry {self.tel is not None}, gate {self.gate is not None})")
        self.spin(3.0)


def result(ok, text):
    print(("PASS  " if ok else "FAIL  ") + text, flush=True)
    return 0 if ok else 1


def do_check(op):
    bad = 0
    op.send("stop")
    op.spin(2.0)
    bad += result(not op.moving(), f"nothing moves before Start (gate v={op.gate.v:.3f} w={op.gate.w:.3f} '{op.gate.limit}')")
    moved = [False]

    def watch():
        moved[0] = moved[0] or op.moving()
        return False
    op.spin(2.5, until=watch, drive=(0.1, 0.0))
    bad += result(moved[0], "drive pad pulses move the rover")
    t0 = time.monotonic()
    op.spin(3.0, until=lambda: not op.moving())
    bad += result(not op.moving(), f"releasing the drive pad stops it in {time.monotonic() - t0:.2f} s")
    op.spin(1.0, drive=(0.0, 0.5))
    a = op.ask("estop")
    t0 = time.monotonic()
    op.spin(3.0, until=lambda: op.gate.estop and not op.moving())
    bad += result(a["accepted"] and op.gate.estop and not op.moving(), f"E-STOP latches and stops ({time.monotonic() - t0:.2f} s, '{op.gate.limit}')")
    a = op.ask("drive", v=0.1, w=0.0)
    bad += result(not a["accepted"], f"drive refused while latched ({a['reason']})")
    a = op.ask("clear_estop", confirm=True)
    op.spin(1.5)
    bad += result(a["accepted"] and not op.gate.estop, "E-STOP released with confirm")
    op.heartbeat = False
    op.spin(3.0)
    a = op.ask("start")
    bad += result(not a["accepted"], f"start refused without a heartbeat ({a['reason']})")
    op.heartbeat = True
    op.spin(1.0)
    t = op.tel
    print(f"      telemetry: t={t.get('t')} mission={t.get('mission')} pose={t.get('pose')} problems={t.get('problems')[:3]}")
    return bad


def do_mission(op, timeout):
    a = op.ask("start")
    if not a["accepted"]:
        return result(False, f"start refused: {a['reason']}")
    t0 = time.monotonic()
    last = [0.0]
    seen = [False]

    def ended():
        state = (op.tel or {}).get("mission")
        seen[0] = seen[0] or state not in (None, "STOPPED", "DONE", "FAULT")
        if time.monotonic() - last[0] > 5.0:
            last[0] = time.monotonic()
            p = op.tel.get("pose") or {}
            print(f"      {time.monotonic() - t0:5.0f} s  t={op.tel.get('t')} mission={state} nav={op.tel.get('nav')} "
                  f"pose=({p.get('x')},{p.get('y')}) gate v={op.gate.v:.2f} w={op.gate.w:.2f} {op.gate.limit}", flush=True)
        return seen[0] and state in ("DONE", "FAULT")
    op.spin(timeout, until=ended)
    state = op.tel.get("mission")
    return result(state == "DONE", f"mission ended {state} after {time.monotonic() - t0:.0f} s (sim t={op.tel.get('t')}) {op.tel.get('reason') or ''}")


def do_nav2(op, timeout):
    """nav:=nav2: Start goes to mission_node; follow /mission/state and the gate until it says DONE or FAILED."""
    states = []
    op.create_subscription(String, "/mission/state", lambda m: states.append((time.monotonic(), m.data)), 10)
    op.spin(2.0)
    a = op.ask("start")
    if not a["accepted"]:
        return result(False, f"start refused: {a['reason']}")
    t0 = time.monotonic()
    last, seen, moved = [0.0], [0], [False]

    def ended():
        moved[0] = moved[0] or op.moving()
        for _, s in states[seen[0]:]:
            print(f"      {time.monotonic() - t0:5.0f} s  mission_node: {s}", flush=True)
        seen[0] = len(states)
        if time.monotonic() - last[0] > 10.0:
            last[0] = time.monotonic()
            p = op.tel.get("pose") or {}
            print(f"      {time.monotonic() - t0:5.0f} s  pose=({p.get('x')},{p.get('y')}) gate v={op.gate.v:.2f} w={op.gate.w:.2f} {op.gate.limit}", flush=True)
        return any(s == "DONE" or s.startswith("FAILED") for t, s in states if t >= t0)
    op.spin(timeout, until=ended)
    final = states[-1][1] if states else "nothing from mission_node"
    p = op.tel.get("pose") or {}
    return result(final == "DONE" and moved[0], f"Nav2 mission ended '{final}' after {time.monotonic() - t0:.0f} s at ({p.get('x')},{p.get('y')})")


def do_kill(op, node, drive):
    op.send("stop")
    op.spin(1.0)
    moved = op.spin(6.0, until=op.moving, drive=drive)
    if not moved:
        return result(False, f"could not get the rover turning before killing {node} (gate '{op.gate.limit}')")
    op.spin(1.0, drive=drive)
    pat = f"lib/caterpillar_ros/{node}"
    print(f"      killing {node} wall={time.time():.3f}", flush=True)
    killed = subprocess.run(["pkill", "-9", "-f", pat]).returncode == 0
    t0 = time.monotonic()
    n0 = op.gate_n
    stopped = op.spin(6.0, until=lambda: op.gate_n > n0 and not op.moving(), drive=drive)
    dt = time.monotonic() - t0
    if node in ("base_node", "brain_node", "mission_node"):
        op.spin(1.0)
        return result(killed, f"killed {node}: the launch shuts down with it; the stop time is in the hardware host log ('motors to zero')")
    return result(killed and stopped, f"killed {node}: motor gate at zero after {dt:.2f} s ('{op.gate.limit}') while drive pulses kept coming")


def do_rates(op):
    from rosidl_runtime_py.utilities import get_message
    topics = ["/rover/state", "/imu/data", "/scan", "/camera/image_raw/compressed", "/camera/depth/image_rect_raw", "/depth/points",
              "/odom", "/map", "/hazards", "/caterpillar/telemetry"]
    op.spin(2.0)
    types = dict(op.get_topic_names_and_types())
    counts = {}
    subs = []
    for t in topics:
        if t in types:
            counts[t] = 0
            subs.append(op.create_subscription(get_message(types[t][0]), t, lambda m, k=t: counts.__setitem__(k, counts[k] + 1), qos_profile_sensor_data))
    op.spin(2.0)
    for k in counts:
        counts[k] = 0
    op.spin(8.0)
    for t in topics:
        print(f"      {t:34s} {counts[t] / 8.0:6.1f} Hz" if t in counts else f"      {t:34s}  not published")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["check", "mission", "nav2", "kill", "rates"])
    ap.add_argument("--node", default="imu_node")
    ap.add_argument("--drive", default="0,0.5", help="kill test: drive pulse v,w used to get the rover moving")
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--ready", type=float, default=90.0)
    a = ap.parse_args()
    rclpy.init()
    op = Operator()
    try:
        op.ready(a.ready)
        if a.what == "check":
            return do_check(op)
        if a.what == "mission":
            return do_mission(op, a.timeout)
        if a.what == "nav2":
            return do_nav2(op, a.timeout)
        if a.what == "kill":
            return do_kill(op, a.node, tuple(float(x) for x in a.drive.split(",")))
        return do_rates(op)
    finally:
        try:
            if a.what != "rates":
                op.send("stop")
                op.spin(0.5)
        finally:
            op.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
