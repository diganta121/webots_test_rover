"""Line protocol of the mechanism ESP32 v2 (firmware/mechanism_esp32_v2/mechanism_esp32_v2.ino). One place for encode / parse so the
firmware, the adapter, the fake board in the tests and the docs cannot drift apart. The legacy actions (HELLO, PING, ACTION, ABORT,
DONE, NACK, MECH) are unchanged; this adds the joint stream and the current stream.

    host -> board                                   board -> host
    HELLO,1                                         HELLO_ACK,1,ESP32_MECHANISM,2
    JOINTS,seq,a1,a2,a3,a4,a5   (servo deg x10)     ARM,jseq,state,a1,a2,a3,a4,a5   (actual deg x10, ~20 Hz; jseq = last JOINTS applied)
    SPEED,seq,dps_x10  (slew limit, deg/s x10)      CUR,ts_ms,left_mA,right_mA,total_mA,mV   (~50 Hz)
    HOLD,seq   (freeze where the servos are)        OVL,reason,total_mA   (the firmware's own last-line stop: it holds the servos)
    RELAX,seq  (stop driving the servos)            NACKJ,seq,CODE   (LIMITS_NOT_CONFIRMED | BAD_ANGLE | FORMAT)
    seq is increasing; a seq <= the last one is ignored (no replay). Angles are SERVO degrees; the board clamps them to its own limits.
"""
from dataclasses import dataclass, field
from typing import List, Optional

N_SERVOS = 5


@dataclass
class CurSample:
    ts_ms: int
    left_mA: float
    right_mA: float
    total_mA: float
    mV: float
    t: float = 0.0                        # host receive time (s), set by the adapter


@dataclass
class ArmReport:
    jseq: int
    state: str
    servo_deg: List[float] = field(default_factory=list)


@dataclass
class Overload:
    reason: str
    total_mA: float


@dataclass
class JointNack:
    seq: int
    code: str


def encode_joints(seq, servo_deg):
    if len(servo_deg) != N_SERVOS:
        raise ValueError(f"JOINTS needs {N_SERVOS} angles, got {len(servo_deg)}")
    return "JOINTS,%d,%s" % (seq, ",".join(str(int(round(float(a) * 10))) for a in servo_deg))


def encode_speed(seq, dps):
    return "SPEED,%d,%d" % (seq, int(round(float(dps) * 10)))


def encode_hold(seq):
    return "HOLD,%d" % seq


def encode_relax(seq):
    return "RELAX,%d" % seq


def parse_line(line):
    """-> CurSample | ArmReport | Overload | JointNack | None (anything else, or a garbled line: ignored, never raises)."""
    try:
        p = line.strip().split(",")
        k = p[0]
        if k == "CUR" and len(p) == 6:
            return CurSample(int(p[1]), float(p[2]), float(p[3]), float(p[4]), float(p[5]))
        if k == "ARM" and len(p) == 3 + N_SERVOS:
            return ArmReport(int(p[1]), p[2], [int(x) / 10.0 for x in p[3:]])
        if k == "OVL" and len(p) == 3:
            return Overload(p[1], float(p[2]))
        if k == "NACKJ" and len(p) == 3:
            return JointNack(int(p[1]), p[2])
    except (ValueError, IndexError, AttributeError):
        return None
    return None
