#!/bin/bash
# Webots + the ROS stack + every calibration step (tools/ros_calib_check.py), then stop both. Uses its own settings and data folders; saves nothing.
#   bash tools/ros_calib_check.sh [--steps depth_floor cam_focal vo_scale]
# Needs the machine for itself: 'rover.sh down' at the end stops EVERY ROS run of this project, so it refuses to start next to another one.
cd "$(dirname "$0")/.." || exit 2
if pgrep -x webots-bin >/dev/null || pgrep -f 'brain_node' >/dev/null; then echo "another Webots or ROS run is open: not starting"; exit 3; fi
export PYTHONPATH="$HOME/.local/share/caterpillar-pylib${PYTHONPATH:+:$PYTHONPATH}"
S=$(mktemp -d "${TMPDIR:-/tmp}/ros_calib_XXXX") || exit 2
mkdir "$S/cfg" "$S/data"
export CATERPILLAR_CONFIG_DIR=$S/cfg CATERPILLAR_DATA_DIR=$S/data
CATERPILLAR_OVERRIDES=$(python3 tools/ros_calib_check.py --print-start) || exit 2
export CATERPILLAR_OVERRIDES
python3 tools/ros_calib_check.py --make-world worlds/lunar_arena.wbt "$S/world.wbt" || exit 2
env --default-signal=INT python3 -u tools/webots_run.py --world "$S/world.wbt" --keep-open --realtime --render --env CATERPILLAR_IO_SERVER=1 \
  --overrides "$CATERPILLAR_OVERRIDES" > "$S/webots.log" 2>&1 &
WB=$!
sleep 12
bash scripts/rover.sh up webots --no-server --no-gui --no-rviz > "$S/ros.log" 2>&1 &
for _ in $(seq 60); do curl -s -m 3 http://127.0.0.1:8765/api/state | grep -q '"selftest"' && break; sleep 1; done
sleep 8
python3 -u tools/ros_calib_check.py --json "$S/result.json" "$@"; RC=$?
bash scripts/rover.sh down
kill -INT $WB; wait $WB
echo "logs: $S"
exit $RC
