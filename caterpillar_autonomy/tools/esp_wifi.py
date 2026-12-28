#!/usr/bin/env python3
"""Give an ESP32 board its Wi-Fi network over USB and print its address. No drive commands. Stop the rover app first.
  motor board (motor_esp32_test):    python3 tools/esp_wifi.py motor  /dev/ttyUSB0
  sensor board (lidar_imu_esp32):    python3 tools/esp_wifi.py sensor /dev/ttyUSB1"""
import getpass
import re
import sys
import time

import serial

if len(sys.argv) != 3 or sys.argv[1] not in ("motor", "sensor"):
    sys.exit(__doc__)
board, port = sys.argv[1], sys.argv[2]
key, baud = ("motor_port", 115200) if board == "motor" else ("lidar_port", 921600)
ssid = input("Wi-Fi name (2.4 GHz): ").strip()
password = getpass.getpass("Wi-Fi password: ")
s = serial.Serial(port, baud, timeout=0.1)
time.sleep(3 if board == "motor" else 16)      # opening the port resets the board; the sensor board first tries its old network for 12 s
s.write(f"WIFI,{ssid},{password}\n".encode())
buf, end, asked = b"", time.time() + 35, 0.0
while time.time() < end:
    if time.time() - asked > 1.0:
        s.write(b"NET?\n")
        asked = time.time()
    buf = (buf + s.read(4096))[-4000:]
    m = re.search(rb"NET,STA,([\d.]+)", buf)
    if m:
        print(f"connected: {key}: tcp://{m.group(1).decode()}:8888")
        break
else:
    sys.exit("not connected: check name and password, and that it is a 2.4 GHz network" if buf else f"no reply on {port}: wrong port?")
s.close()
