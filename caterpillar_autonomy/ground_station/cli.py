"""python ground_station.py --rover 127.0.0.1:8770 [--port 8780] [--host 127.0.0.1]"""
import argparse
import sys
import time

from .advisor import GsAdvisor
from .mirror import Mirror
from .web import Web


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rover", default="127.0.0.1:8770", help="host:port of the rover's telemetry stream (telemetry.port)")
    ap.add_argument("--host", default="127.0.0.1", help="web bind address (0.0.0.0 = other devices on the LAN; set CATERPILLAR_TOKEN first, see SECURITY in GUI_SPLIT.md)")
    ap.add_argument("--port", type=int, default=8780, help="web port of the ground station dashboard")
    ap.add_argument("--sse-hz", type=float, default=10.0, help="most state pushes per second to a browser")
    a = ap.parse_args(argv)
    host, _, port = a.rover.rpartition(":")
    m = Mirror(host or "127.0.0.1", int(port)).start()
    m.advisor = GsAdvisor(m).start()                  # idle unless the rover says ai.enabled + ai.backend: ground_station (AI_LAN.md)
    w = Web(m, a.host, a.port, a.sse_hz).start()
    print(f"[ground station] dashboard http://{'127.0.0.1' if a.host in ('0.0.0.0', '') else a.host}:{w.port}   rover {a.rover} (reconnects by itself)", flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        m.advisor.stop()
        m.stop()
        w.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
