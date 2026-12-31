#!/usr/bin/env bash
# Competition bot on a Jetson Orin, JetPack 7.2 (Ubuntu 24.04, ROS 2 Jazzy). Never run on a Jetson: UNVERIFIED.
#   bash scripts/setup_final.sh --dry-run    # print only
#   bash scripts/setup_final.sh              # install, build, preflight
# Starts nothing and moves nothing. The general steps are scripts/install_ubuntu.sh; this adds what bots.final needs.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
DRY=0; [ "${1:-}" = --dry-run ] && DRY=1
run() { if [ "$DRY" = 1 ]; then echo "[dry-run] $*"; else "$@"; fi; }

if [ "$DRY" = 1 ]; then bash scripts/install_ubuntu.sh --dry-run; else bash scripts/install_ubuntu.sh --yes; fi
run sudo apt-get install -y ros-jazzy-rplidar-ros i2c-tools
run sudo usermod -aG i2c,dialout,video "${USER:-$(id -un)}"
run python3 -m pip install --user --break-system-packages adafruit-circuitpython-bno08x adafruit-blinka     # the BNO086
run bash scripts/rover.sh fix-opencv
run bash scripts/rover.sh build
run env CATERPILLAR_BOT=final CATERPILLAR_NO_WALLS=1 python3 tools/comp_preflight.py
echo "Next: docs/BRINGUP_FINAL.md. Log out and in once so the new groups count."
