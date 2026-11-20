import pytest
from mission.sequencer import MechanismSequencer


class FakeDevices:
    mechanism_online = True

    def __init__(self):
        self.servo_calls = []
        self.cancelled = []

    def servo(self, *args):
        self.servo_calls.append(args)
        return True

    def pop_action_event(self, seq):
        return None

    def cancel_action(self, seq):
        self.cancelled.append(seq)


def _cfg(steps):
    return {
        "mechanism": {"enabled": True, "sequences": {"EXCAVATE": steps}},
        "safety": {"allow_reverse_without_rear_sensor": False, "max_command_fraction": 0.2},
    }


def test_sequencer_starts_configured_servo_step():
    dev = FakeDevices()
    sequencer = MechanismSequencer(
        _cfg([{"type": "servo", "servo": "ARM", "angle_deg": 90, "slew_deg_s": 20, "dwell_ms": 100}]),
        dev, lambda *_: True, lambda: None,
    )
    sequencer.start("EXCAVATE")
    assert sequencer.state == "WAIT_SERVO"
    assert dev.servo_calls[0][0:4] == ("ARM", 90.0, 20.0, 100)


def test_sequencer_blocks_unverified_reverse():
    dev = FakeDevices()
    sequencer = MechanismSequencer(
        _cfg([{"type": "drive", "direction": "reverse", "duration_s": 0.5, "speed_fraction": 0.04}]),
        dev, lambda *_: True, lambda: None,
    )
    with pytest.raises(RuntimeError, match="Reverse step blocked"):
        sequencer.start("EXCAVATE")
    assert sequencer.state == "ERROR"


def test_sequencer_requires_mechanism_enable():
    cfg = _cfg([])
    cfg["mechanism"]["enabled"] = False
    sequencer = MechanismSequencer(cfg, FakeDevices(), lambda *_: True, lambda: None)
    with pytest.raises(RuntimeError, match="disabled"):
        sequencer.start("EXCAVATE")
