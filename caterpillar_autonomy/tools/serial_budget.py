#!/usr/bin/env python3
"""Will the LiDAR (+IMU) stream fit the serial link?  (review item 5)

Examples:
  python tools/serial_budget.py                              # firmware/lidar_imu_esp32 (compact points + 50 Hz IMU) at 921600
  python tools/serial_budget.py --original                   # your original Delta2C Stage 1 sketch (long point lines, no IMU)
  python tools/serial_budget.py --points 450 --scan-hz 6 --baud 115200 --imu-hz 50
Serial 8N1 = 10 bits per byte on the wire, so capacity = baud / 10 bytes per second.
"""
import argparse

ap = argparse.ArgumentParser()
ap.add_argument("--points", type=int, default=400, help="valid points per revolution")
ap.add_argument("--scan-hz", type=float, default=6.0)
ap.add_argument("--bytes-per-point", type=float, default=21.0, help="compact 'P,12,123.4,1234,47\\r\\n' is about 21 bytes")
ap.add_argument("--imu-hz", type=float, default=50.0)
ap.add_argument("--bytes-per-imu", type=float, default=104.0, help="the 19-field IMU line is about 104 bytes")
ap.add_argument("--baud", type=int, default=921600)
ap.add_argument("--original", action="store_true", help="original sketch: ~36-byte point lines, no IMU")
a = ap.parse_args()
if a.original:
    a.bytes_per_point, a.imu_hz = 36.0, 0.0
need = a.points * a.scan_hz * a.bytes_per_point + a.imu_hz * a.bytes_per_imu + 2 * 40
cap = a.baud / 10.0
print(f"needed   {need:9.0f} bytes/s")
print(f"capacity {cap:9.0f} bytes/s at {a.baud} baud")
print(f"load     {100 * need / cap:9.0f} %")
if need > cap:
    print("OVER CAPACITY: use the sketch's TCP port 8888 (Wi-Fi), a lower point count, or a shorter line format.")
elif need > 0.75 * cap:
    print("Tight: adding the IMU or a second stream may drop data. Prefer TCP.")
else:
    print("OK")
