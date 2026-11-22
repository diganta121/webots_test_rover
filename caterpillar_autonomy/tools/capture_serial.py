#!/usr/bin/env python3
"""Record raw lines from a serial port or tcp://host:port to a file (to see exactly what a board sends).
  python tools/capture_serial.py COM7 921600 --seconds 5
  python tools/capture_serial.py tcp://192.168.4.1:8888 --seconds 5
"""
import argparse
import socket
import time

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("baud", type=int, nargs="?", default=115200)
ap.add_argument("--seconds", type=float, default=5.0)
ap.add_argument("--out", default="capture.txt")
a = ap.parse_args()
buf, t0 = b"", time.time()
if a.port.startswith("tcp://"):
    h, p = a.port[6:].split(":")
    s = socket.create_connection((h, int(p)), timeout=4)
    s.settimeout(0.2)
    while time.time() - t0 < a.seconds:
        try:
            buf += s.recv(65536)
        except socket.timeout:
            pass
else:
    import serial
    s = serial.Serial(a.port, a.baud, timeout=0.2)
    while time.time() - t0 < a.seconds:
        buf += s.read(65536)
open(a.out, "wb").write(buf)
lines = buf.decode("ascii", "ignore").splitlines()
print(f"{len(buf)} bytes, {len(lines)} lines in {a.seconds}s -> {a.out}  ({len(buf) / a.seconds:.0f} B/s)")
for l in lines[:12]:
    print("  ", l)
