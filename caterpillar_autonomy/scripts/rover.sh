#!/usr/bin/env bash
# rover.sh: the ROS side of the stack (ROS 2 Jazzy, Ubuntu 24.04, WSL distro cac-jazzy or a Jetson / Linux laptop). LF line endings.
# Windows users run it through scripts/rover.ps1 (one entry point); this file works alone on Linux / Jetson.
#
#   bash scripts/rover.sh check
#   bash scripts/rover.sh build
#   bash scripts/rover.sh up <sim|webots|hw|monitor> [--nav native|nav2|explorer] [--world NAME] [--no-rviz] [--no-gui] [--stage N] [--max-pwm N] [--no-server] [--ai MODEL] [--headless] [--no-dashboard]
#   bash scripts/rover.sh status
#   bash scripts/rover.sh probe <check|mission|nav2|rates|kill --node X>     test a running stack (it MOVES the rover)
#   bash scripts/rover.sh down
#   bash scripts/rover.sh calibrate [--stage N]   real rover: stops ROS and opens the calibration website with the motors (it MOVES the rover when you say so)
#   bash scripts/rover.sh fix-opencv        no sudo: a newer OpenCV for this stack (Ubuntu's 4.6 crashes it)
#   bash scripts/rover.sh setup-yolo         optional isolated YOLO runtime for brain_node
#
# Modes:
#   sim      kinematic simulator: io_server.py --source sim, then the ROS nodes (bringup, source:=sim)
#   hw       the real rover: io_server.py --source hw (wheels up, power cut-off in reach; see ROVER_DAY.md)
#   webots   starts Webots on Windows (through rover.ps1; the controller is the hardware host), then the ROS nodes here
#   monitor  no robot: RViz with rover.rviz and the operator window
# --no-server: do not start io_server.py here (hw/sim: it runs elsewhere, e.g. on the Windows host).
#
# Environment (all optional): ROS_DISTRO_WANTED (jazzy), ROS_DOMAIN_ID (42), CATERPILLAR_PYLIB (~/.local/share/caterpillar-pylib).
# The stack folder is found from this file's location; CATERPILLAR_STACK is exported for the ROS launch files.
# Nothing here uses `pkill python`: stops are by process group (setsid), then by the exact command patterns in NAME_PATTERNS.

STACK_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$STACK_DIR/ros2_ws"
DISTRO="${ROS_DISTRO_WANTED:-jazzy}"
PYLIB="${CATERPILLAR_PYLIB:-$HOME/.local/share/caterpillar-pylib}"
YOLO_ENV="${CATERPILLAR_YOLO_ENV:-$HOME/.local/share/caterpillar-yolo}"
OPENCV_VERSION="4.10.0.84"                       # numpy 1.x compatible (Ubuntu 24.04 ships numpy 1.26)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"      # the same number on every machine that should talk (robot.yaml ros.domain_id)
export CATERPILLAR_STACK="$STACK_DIR"
RUN_DIR="$HOME/.cache/caterpillar_ros"
PIDS_FILE="$RUN_DIR/pids"
RVIZ_CONFIG="$WS/src/caterpillar_description/rviz/rover.rviz"
# Processes this script may stop (pkill -f patterns; regular expressions). Nav2 names are the nodes the bringup starts.
NAME_PATTERNS=(
  "io_server.py"
  "ros2 launch caterpillar_ros"
  "caterpillar_ros/lib"
  "lib/caterpillar_ros"
  "ros\.gui"
  "rviz2 -d .*rover\.rviz"
  "planner_server"
  "rtabmap"
  "controller_server"
  "bt_navigator"
  "behavior_server"
  "smoother_server"
  "collision_monitor"
  "velocity_smoother"
  "lifecycle_manager"
  "waypoint_follower"
)
ALIVE_PATTERN="$(IFS='|'; echo "${NAME_PATTERNS[*]}")"
CHILD_PGS=()                                    # NOT named GROUPS: that is a bash built-in that ignores assignments

red()   { printf '\033[31m%s\033[0m\n' "$*"; }
green() { printf '\033[32m%s\033[0m\n' "$*"; }
warn()  { printf '\033[33m%s\033[0m\n' "$*"; }
die()   { red "$*"; exit 2; }

source_ros() {
  if [ ! -f "/opt/ros/$DISTRO/setup.bash" ]; then
    die "ROS 2 $DISTRO is not installed (no /opt/ros/$DISTRO). In WSL use:  wsl -d cac-jazzy"
  fi
  # NOT under `set -u`: ROS's setup scripts read unset variables
  # shellcheck disable=SC1090
  source "/opt/ros/$DISTRO/setup.bash"
  if [ -f "$WS/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
  fi
  [ -d "$PYLIB/cv2" ] && export PYTHONPATH="$PYLIB:$PYTHONPATH"     # prepend, keep what ROS set
  cd "$STACK_DIR" || die "cannot enter $STACK_DIR"
}

# prints "<version> <ok|CRASH|missing>"; the aruco call runs in a child process because the bad OpenCV segfaults
cv_status() {
  python3 - <<'PY' 2>/dev/null
import subprocess, sys
try:
    import cv2
except Exception:
    print("- missing"); sys.exit(0)
rc = subprocess.run([sys.executable, "-c", "import cv2; cv2.aruco.DetectorParameters(); cv2.aruco.ArucoDetector"], capture_output=True).returncode
print(cv2.__version__, "ok" if rc == 0 else "CRASH")
PY
}

require_cv() {
  local cvv cvs
  read -r cvv cvs <<<"$(cv_status)"
  if [ "$cvs" != "ok" ]; then
    die "OpenCV $cvv is $cvs: the stack would crash with a bare 'Segmentation fault'. Fix (no sudo):  bash scripts/rover.sh fix-opencv"
  fi
}

cmd_fix_opencv() {
  echo "Downloading opencv-python-headless $OPENCV_VERSION (about 50 MB) into $PYLIB ..."
  mkdir -p "$PYLIB" || die "cannot create $PYLIB"
  python3 - "$PYLIB" "$OPENCV_VERSION" <<'PY' || die "Download failed (no internet?). Try again."
import io, json, sys, urllib.request, zipfile
dest, ver = sys.argv[1], sys.argv[2]
data = json.load(urllib.request.urlopen(f"https://pypi.org/pypi/opencv-python-headless/{ver}/json", timeout=60))
whl = [u for u in data["urls"] if "manylinux" in u["filename"] and "x86_64" in u["filename"]][0]
blob = urllib.request.urlopen(whl["url"], timeout=600).read()
zipfile.ZipFile(io.BytesIO(blob)).extractall(dest)
print("unpacked", whl["filename"])
PY
  local cvv cvs
  # the new cv2 lives in $PYLIB, which only source_ros puts on PYTHONPATH: add it for this re-test
  export PYTHONPATH="$PYLIB${PYTHONPATH:+:$PYTHONPATH}"
  read -r cvv cvs <<<"$(cv_status)"
  if [ "$cvs" = "ok" ]; then green "OpenCV $cvv works now. Run:  bash scripts/rover.sh check"; else die "OpenCV is still $cvs ($cvv)."; fi
}

cmd_setup_yolo() {
  local venv="$YOLO_ENV"
  echo "Installing optional ROS YOLO dependencies into $venv ..."
  python3 -m venv --system-site-packages "$venv" || die "Could not create $venv (install python3-venv first)."
  "$venv/bin/python" -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu || die "Could not install CPU PyTorch in $venv."
  "$venv/bin/python" -m pip install -r "$STACK_DIR/requirements-yolo.txt" || die "YOLO dependency installation failed."
  "$venv/bin/python" -c 'import ultralytics, torch; print("ultralytics", ultralytics.__version__, "torch", torch.__version__)' \
    || die "YOLO packages installed but could not be imported."
}

# ------------------------------------------------------------------ check
cmd_check() {
  local bad=0 warned=0 line
  if [ -r /etc/os-release ]; then . /etc/os-release; else red "FAIL  not Ubuntu (no /etc/os-release)"; return 1; fi
  echo "Ubuntu: $PRETTY_NAME"
  if [ "${VERSION_ID:-}" = "24.04" ]; then green "  PASS  Ubuntu 24.04"; else warn "  WARN  Jazzy needs Ubuntu 24.04 (this is ${VERSION_ID:-?})"; warned=1; fi
  if [ -f "/opt/ros/$DISTRO/setup.bash" ]; then green "  PASS  ROS 2 $DISTRO installed"; else red "  FAIL  ROS 2 $DISTRO not installed (WSL: wsl -d cac-jazzy)"; bad=1; fi
  if [ $bad = 0 ]; then source_ros; fi
  if [ $bad = 0 ]; then
    for m in rclpy numpy yaml serial PIL; do
      if python3 -c "import $m" 2>/dev/null; then green "  PASS  python module $m"
      else red "  FAIL  python module $m missing: sudo apt install python3-numpy python3-yaml python3-serial python3-pil"; bad=1; fi
    done
    local cvv cvs
    read -r cvv cvs <<<"$(cv_status)"
    if [ "$cvs" = "ok" ]; then green "  PASS  OpenCV $cvv (needs 4.7 or newer)"
    else red "  FAIL  OpenCV $cvv is $cvs: the stack crashes with it. Fix (no sudo):  bash scripts/rover.sh fix-opencv"; bad=1; fi
    local pkgs
    pkgs="$(ros2 pkg list 2>/dev/null)"
    for p in nav2_bt_navigator nav2_controller nav2_planner nav2_collision_monitor nav2_regulated_pure_pursuit_controller \
             spatio_temporal_voxel_layer xacro joint_state_publisher robot_state_publisher rviz2; do
      if printf '%s\n' "$pkgs" | grep -qx "$p"; then green "  PASS  apt package $p"
      else red "  FAIL  $p missing: sudo apt install ros-$DISTRO-${p//_/-}"; bad=1; fi
    done
  fi
  if [ -f "$WS/install/setup.bash" ] && [ -d "$WS/install/caterpillar_description" ]; then green "  PASS  workspace built ($WS/install)"
  else warn "  WARN  workspace not built yet: bash scripts/rover.sh build"; warned=1; fi
  if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then green "  PASS  a display is available (WSLg): RViz and the operator window can open"
  else warn "  WARN  no display: RViz and the GUI cannot open (WSL: wsl --update, then wsl --shutdown)"; warned=1; fi
  # the real rover run from Linux (`up hw` without Windows). WARN only: sim, webots and the Windows-host route do not need these.
  if ! grep -qi microsoft /proc/version 2>/dev/null; then
    if id -nG | grep -qw dialout; then green "  PASS  user is in the dialout group (serial ports)"
    else warn "  WARN  serial ports need:  sudo usermod -aG dialout $USER   (then log out and in)"; warned=1; fi
    if compgen -G "/dev/ttyUSB*" >/dev/null || compgen -G "/dev/ttyACM*" >/dev/null; then green "  PASS  serial ports: $(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | tr '
' ' ')"
    else warn "  WARN  no /dev/ttyUSB* or /dev/ttyACM*: motor board / LiDAR not plugged in"; warned=1; fi
    for m in pyrealsense2 pupil_apriltags; do
      if python3 -c "import $m" 2>/dev/null; then green "  PASS  python module $m (real hardware)"
      else warn "  WARN  python module $m missing (needed for the real rover): see docs/QUICKSTART.md, 'Directly on Linux'"; warned=1; fi
    done
  fi
  echo "ROS_DOMAIN_ID = $ROS_DOMAIN_ID  (the same number on every machine that should see each other)"
  if [ $bad = 0 ]; then
    if [ $warned = 1 ]; then warn "ALL NEEDED PARTS PRESENT (see the WARN lines)."; else green "ALL NEEDED PARTS PRESENT."; fi
  else
    red "Fix the FAIL lines above, then run check again."
  fi
  return $bad
}

# ------------------------------------------------------------------ build
cmd_build() {
  [ -d "$WS/src" ] || die "no workspace at $WS (the packages are written in ros2_ws/src)"
  source_ros
  cd "$WS" || die "cannot enter $WS"
  colcon build || die "colcon build failed"
  green "built: $WS/install"
}

# ------------------------------------------------------------------ process groups
# Start a child in its own session/process group, so one signal stops it and everything it started.
start_group() {   # label command...
  local label="$1"; shift
  setsid "$@" &
  local pg=$!
  CHILD_PGS+=("$pg")
  mkdir -p "$RUN_DIR"
  echo "$label $pg" >> "$PIDS_FILE"
  LAST_PG=$pg
}

group_alive() { kill -0 -- "-$1" 2>/dev/null; }

stop_groups() {   # stops the groups in the list given; SIGINT, up to 8 s, then SIGKILL
  local pg i alive
  [ $# -gt 0 ] || return 0
  for pg in "$@"; do kill -INT -- "-$pg" 2>/dev/null; done
  for i in $(seq 1 80); do
    alive=0
    for pg in "$@"; do group_alive "$pg" && alive=1; done
    [ $alive = 0 ] && break
    sleep 0.1
  done
  for pg in "$@"; do group_alive "$pg" && kill -KILL -- "-$pg" 2>/dev/null; done
}

recorded_groups() {
  [ -f "$PIDS_FILE" ] || return 0
  awk '{print $2}' "$PIDS_FILE"
}

cleanup() {                                   # $1 = what made us stop
  trap - INT TERM HUP EXIT
  echo "rover.sh: stopping (${1:-end})"
  if [ "${STARTED_WEBOTS:-false}" = true ]; then STARTED_WEBOTS=false; win_rover webots-stop; fi
  if [ ${#CHILD_PGS[@]} -gt 0 ]; then
    echo; echo "Stopping the ROS run (SIGINT, then SIGKILL after 8 s) ..."
    stop_groups "${CHILD_PGS[@]}"
  fi
  rm -f "$PIDS_FILE"
}

# ------------------------------------------------------------------ Webots lives on Windows: reach it from WSL through rover.ps1
WEBOTS_PID_FILE="$STACK_DIR/logs/ros_run/webots.pid"
powershell_exe() {
  command -v powershell.exe 2>/dev/null || { [ -x /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe ] && echo /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe; }
}
win_rover() {   # run scripts/rover.ps1 on the Windows side
  local ps; ps="$(powershell_exe)"; [ -n "$ps" ] || return 1
  "$ps" -NoProfile -ExecutionPolicy Bypass -File "$(wslpath -w "$STACK_DIR/scripts/rover.ps1")" "$@" < /dev/null
}

# ------------------------------------------------------------------ up
cmd_up() {
  local mode="${1:-}"; shift || true
  case "$mode" in sim|webots|hw|monitor) ;; *) die "usage: rover.sh up <sim|webots|hw|monitor> [options]" ;; esac
  local nav=native rviz=true gui=true server=true stage="" maxpwm="" ai="" headless=false web=true world=lunar_arena
  while [ $# -gt 0 ]; do
    case "$1" in
      --nav) nav="${2:-}"; shift 2 ;;
      --world) world="${2:-}"; shift 2 ;;           # webots: the world name (worlds/<name>.wbt)
      --no-rviz) rviz=false; shift ;;
      --no-gui) gui=false; shift ;;
      --no-server) server=false; shift ;;
      --headless) headless=true; shift ;;           # webots: no 3D view
      --no-dashboard) web=false; shift ;;           # no calibration website
      --stage) stage="${2:-}"; shift 2 ;;
      --max-pwm) maxpwm="${2:-}"; shift 2 ;;
      --ai) ai="${2:-}"; shift 2 ;;                 # run the AI advisor here: --ai ollama:qwen2.5vl:3b | mock
      *) die "unknown option: $1" ;;
    esac
  done
  case "$nav" in native|nav2|explorer) ;; *) die "--nav must be native, nav2 or explorer" ;; esac
  [ -d "$WS/src/caterpillar_description" ] || die "no workspace at $WS"
  if [ ! -f "$WS/install/setup.bash" ]; then
    echo "The workspace is not built yet: building it first."
    cmd_build || die "build failed"
  fi
  source_ros
  require_cv
  if [ -s "$PIDS_FILE" ]; then
    warn "a previous run left $PIDS_FILE: stopping the groups it recorded"
    local old=()
    while read -r pg; do [ -n "$pg" ] && old+=("$pg"); done < <(recorded_groups)
    stop_groups "${old[@]}"
    rm -f "$PIDS_FILE"
  fi
  mkdir -p "$RUN_DIR"; : > "$PIDS_FILE"
  # a signal must END the script after the cleanup (a plain `trap cleanup` would carry on, with no traps left)
  trap 'cleanup INT; exit 130' INT
  trap 'cleanup TERM; exit 143' TERM
  trap 'cleanup HUP; exit 129' HUP
  trap 'cleanup EXIT' EXIT
  local rc=0

  if [ "$mode" = monitor ]; then
    [ -f "$RVIZ_CONFIG" ] || die "missing $RVIZ_CONFIG"
    if [ "$rviz" = true ]; then start_group rviz2 rviz2 -d "$RVIZ_CONFIG"; fi
    if [ "$gui" = true ]; then
      start_group gui python3 -u -m ros.gui
    fi
    if [ -n "$ai" ]; then start_group ai ros2 run caterpillar_ros ai_advisor_node --ros-args -p source:=hw -p model:="$ai"; fi
    wait_for_children
    return 0
  fi

  if [ "$server" = true ] && { [ "$mode" = sim ] || [ "$mode" = hw ]; }; then
    local io_args=(python3 -u io_server.py --source "$mode")
    [ -n "$stage" ] && io_args+=(--stage "$stage")
    [ -n "$maxpwm" ] && io_args+=(--max-pwm "$maxpwm")
    if [ "$mode" = hw ]; then mkdir -p logs/ros_run; io_args+=(--tap-file logs/ros_run/motor_lines.txt); fi
    echo "Starting the hardware host: ${io_args[*]}"
    start_group io_server "${io_args[@]}"
  elif [ "$server" = true ] && [ "$mode" = webots ]; then
    if [ -n "$(powershell_exe)" ]; then
      local wa=(webots-start -World "$world")
      [ "$headless" = true ] && wa+=(-Headless)
      [ -n "$stage" ] && wa+=(-Stage "$stage")
      STARTED_WEBOTS=true
      win_rover "${wa[@]}" || die "could not start Webots on Windows"
    else
      warn "no Windows side here: start Webots yourself with CATERPILLAR_IO_SERVER=1 (the controller then runs the io server)."
    fi
  fi

  if [ -n "$ai" ]; then start_group ai ros2 run caterpillar_ros ai_advisor_node --ros-args -p source:="$mode" -p model:="$ai"; fi
  local launch_args=(source:="$mode" nav:="$nav" rviz:="$rviz" gui:="$gui" dashboard:="$web")
  [ "$web" = true ] && green "Calibration / setup website: http://127.0.0.1:8765  (open it in the Windows browser once the nodes are up)"
  [ -n "$stage" ] && launch_args+=(stage:="$stage")
  echo "Starting the ROS nodes: ros2 launch caterpillar_ros bringup.launch.py ${launch_args[*]}"
  start_group bringup ros2 launch caterpillar_ros bringup.launch.py "${launch_args[@]}"
  local bringup_pg=$LAST_PG
  wait "$bringup_pg"
  rc=$?
  return $rc
}

wait_for_children() {
  # Wait for the first child to exit (or a signal, which runs cleanup through the trap).
  local pg
  while :; do
    for pg in "${CHILD_PGS[@]}"; do
      if ! group_alive "$pg"; then return 0; fi
    done
    sleep 1
  done
}

# ------------------------------------------------------------------ probe: the scripted operator (tools/ros_probe.py) against a running stack
cmd_probe() {
  source_ros
  require_cv
  exec python3 -u tools/ros_probe.py "$@"
}

# ------------------------------------------------------------------ status / down
cmd_status() {
  echo "Recorded run (pids file $PIDS_FILE):"
  if [ -s "$PIDS_FILE" ]; then cat "$PIDS_FILE"; else echo "  none"; fi
  echo "Processes:"
  if pgrep -fa "$ALIVE_PATTERN" >/dev/null 2>&1; then pgrep -fa "$ALIVE_PATTERN"; else echo "  none"; fi
}

cmd_down() {
  local pgs=()
  while read -r pg; do [ -n "$pg" ] && pgs+=("$pg"); done < <(recorded_groups)
  if [ ${#pgs[@]} -gt 0 ]; then
    stop_groups "${pgs[@]}"
  fi
  rm -f "$PIDS_FILE"
  [ -f "$WEBOTS_PID_FILE" ] && win_rover webots-stop
  local p
  for p in "${NAME_PATTERNS[@]}"; do pkill -f -- "$p" 2>/dev/null || true; done
  sleep 1
  if pgrep -fa "$ALIVE_PATTERN" >/dev/null 2>&1; then
    warn "still running:"; pgrep -fa "$ALIVE_PATTERN"
    return 1
  fi
  green "down: no ROS run processes left"
}

# ------------------------------------------------------------------ calibrate: the steps that move the rover need the boards in one process
cmd_calibrate() {
  local stage=6
  while [ $# -gt 0 ]; do
    case "$1" in
      --stage) stage="${2:-}"; shift 2 ;;
      *) die "usage: rover.sh calibrate [--stage N]" ;;
    esac
  done
  [ -d "$PYLIB" ] && export PYTHONPATH="$PYLIB${PYTHONPATH:+:$PYTHONPATH}"
  cmd_down || die "ROS is still running and holds the boards: not starting the calibration"
  green "Calibration: http://127.0.0.1:8765, Self-test tab. Wheels raised, power cut-off in reach."
  warn "Press 'Save fixes' before you stop this with Ctrl-C: values that are not saved are lost. Then: bash scripts/rover.sh up hw --nav native"
  exec python3 main_real.py --stage "$stage" --mode debug --camera-source realsense --depth
}

usage() { sed -n '2,21p' "$0"; }

cd "$STACK_DIR" || die "cannot enter $STACK_DIR"
case "${1:-help}" in
  check)      cmd_check ;;
  build)      cmd_build ;;
  up)         shift; cmd_up "$@" ;;
  status)     cmd_status ;;
  probe)      shift; cmd_probe "$@" ;;
  down)       cmd_down ;;
  calibrate)  shift; cmd_calibrate "$@" ;;
  fix-opencv) cmd_fix_opencv ;;
  setup-yolo) cmd_setup_yolo ;;
  help|-h|--help) usage ;;
  *)          usage; exit 2 ;;
esac
