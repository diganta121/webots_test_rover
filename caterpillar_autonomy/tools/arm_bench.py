#!/usr/bin/env python3
"""Play ONE arm action on the real board through the same bridge the mission uses. No motor board is opened. THE ARM MOVES.
    python3 tools/arm_bench.py --port /dev/ttyACM0 EXCAVATE      (EXCAVATE | DUMP | ARM_UP)
Ctrl-C freezes the arm and goes back the way it came. Stop the app first: one program per serial port. UNVERIFIED on the arm."""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.environ.setdefault("CATERPILLAR_BOT", "final")
from adapters import hardware as hw                      # noqa: E402
from autonomy.config import load_config                  # noqa: E402


def run(mech, action, seq):
    mech.request(action, seq)
    while mech.st.state == "busy":
        mech.arm_feedback()
        print("\r%s  servos %s   " % (action, mech.arm_servo), end="", flush=True)
        time.sleep(0.05)
    print("\n%s: %s" % (action, mech.st.result))
    return mech.st.result == "DONE"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("action", choices=("EXCAVATE", "DUMP", "ARM_UP"))
    ap.add_argument("--port", required=True, help="the ARM board, e.g. /dev/ttyACM0 or /dev/serial/by-id/...")
    a = ap.parse_args(argv)
    io = hw.HardwareIO.__new__(hw.HardwareIO)            # only its mechanism opener: greets with HELLO, moves nothing
    io.cfg = load_config(profile="hardware")
    io.mech_link_factory = lambda port, baud: hw.SerialLink(port, baud).start()
    mech = io._open_mechanism(a.port)
    if mech is None:
        sys.exit("no arm board answered on " + a.port)
    t0 = time.monotonic()
    while mech.arm_servo is None and time.monotonic() - t0 < 3.0:
        time.sleep(0.05)
        mech.arm_feedback()
    mech.arm_feedback()
    try:
        ok = run(mech, a.action, 1)
    except KeyboardInterrupt:
        mech.halt_motion("Ctrl-C")
        print("\nstopped; going back (Ctrl-C again to freeze and quit)")
        try:
            ok = run(mech, "ARM_UP", 2)
        except KeyboardInterrupt:
            mech.abort()
            ok = False
    finally:
        time.sleep(0.2)
        mech.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
