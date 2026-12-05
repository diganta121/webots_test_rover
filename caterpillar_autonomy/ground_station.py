#!/usr/bin/env python3
"""Ground station: the dashboard of a rover that streams its data (rover: main_real.py --telemetry --no-dashboard).

    python ground_station.py --rover 192.168.1.20:8770          then open http://127.0.0.1:8780
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ground_station.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
