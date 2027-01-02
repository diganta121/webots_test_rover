#!/usr/bin/env bash
# rover.sh: the ROS side of the stack (ROS 2 Jazzy, Ubuntu 24.04, WSL distro cac-jazzy or a Jetson / Linux laptop). LF line endings.
# Windows users run it through scripts/rover.ps1 (one entry point); this file works alone on Linux / Jetson.
#
#   bash scripts/rover.sh check
#   bash scripts/rover.sh build
#   bash scripts/rover.sh up <sim|webots|hw|monitor> [--nav explorer|native|nav2] [--world NAME] [--no-rviz] [--no-gui] [--stage N] [--max-pwm N] [--no-server] [--ai MODEL] [--headless] [--no-dashboard] [--allow-stale] [--floor-map record|steer] [--comp]
#   bash scripts/rover.sh status
#   bash scripts/rover.sh probe <check|mission|nav2|rates|kill --node X>     test a running stack (it MOVES the rover)
#   bash scripts/rover.sh down
#   bash scripts/rover.sh calibrate [--stage N]   real rover: stops ROS and opens the calibration website with the motors (it MOVES the rover when you say so)
#   bash scripts/rover.sh fix-opencv        no sudo: a newer OpenCV for this stack (Ubuntu's 4.6 crashes it)
#   bash scripts/rover.sh fix-realsense     no sudo, no build: Intel's ready-made RealSense package (laptop and Jetson). Not enough: fix-realsense --build
#   bash scripts/rover.sh setup-yolo         optional isolated YOLO runtime for brain_node
#
# Examples (every command and option: ROVER_SH.md):
#   bash scripts/rover.sh up sim                                             simulator, all windows
#   bash scripts/rover.sh up sim --no-rviz --no-gui                          website only: http://127.0.0.1:8765
#   bash scripts/rover.sh up sim --nav native                                our own navigator instead of Nav2
#   bash scripts/rover.sh up webots --world zones_2026 --headless            Webots, another world, no 3D view
#   bash scripts/rover.sh up hw --max-pwm 51 --no-rviz --floor-map record    REAL rover, first start: 20 % power, the floor map only watches
#   bash scripts/rover.sh up hw --no-rviz                                    REAL rover, everything on
#   bash scripts/rover.sh up monitor --no-gui                                only watch a rover on another computer
#   bash scripts/rover.sh calibrate --stage 5                                self-test website, without the arm
#   bash scripts/rover.sh probe mission --timeout 600                        press Start in a running stack and wait for the end (it DRIVES)
#   CATERPILLAR_SLOT=1 bash scripts/rover.sh down                            stop only parallel run 1
#
# Modes:
#   sim      kinematic simulator: io_server.py --source sim, then the ROS nodes (bringup, source:=sim)
#   hw       the real rover: io_server.py --source hw (wheels up, power cut-off in reach; see ROVER_DAY.md)
#   webots   starts Webots (Windows / WSL: on Windows through rover.ps1, the controller is the hardware host; native Linux: here, through
#            tools/webots_run.py, needs webots on PATH or WEBOTS_EXE), then the ROS nodes here. No Webots on this machine: use `up sim`.
#   monitor  no robot: RViz with rover.rviz and the operator window
# --no-server: do not start io_server.py here (hw/sim: it runs elsewhere, e.g. on the Windows host).
#
# Environment (all optional): ROS_DISTRO_WANTED (jazzy), ROS_DOMAIN_ID (42 + slot), CATERPILLAR_PYLIB (~/.local/share/caterpillar-pylib),
# CATERPILLAR_SLOT (run slot N, default 0: parallel runs, see below).
#
# Run slots (docs/PLAN_STRATEGY.md Task C): CATERPILLAR_SLOT=N lets several runs live side by side. The slot sets the default ROS domain (42 + N),
# the pids / Webots pid files (suffix _slotN for N > 0) and, above all, WHAT `down` and `status` touch: only processes whose environment holds the
# same CATERPILLAR_SLOT (unset = 0). The ports are not set here: they come from the config overrides (tools/zone_eval.py --slot N).
# `up` refuses a STALE build (package sources differ from ros2_ws/install: colcon copies them): run `bash scripts/rover.sh build`.
# Option --allow-stale starts anyway (the old copies run; not for evaluations; REFUSED for `up hw`: the real rover never runs an old build).
# Option --floor-map (needs --nav explorer; one run only, nothing is written to a file; FIELD_TEST.md):
#   record  the floor map is only recorded and shown; it cannot steer, slow or stop the rover
#   steer   the floor map steers this run: terrain.use.planner / safety / speed, terrain.route.enabled, explorer.controller pursuit, odom_source fused.
#           The default everywhere since 2026-12-25 (on `up hw` from profiles.hardware; user_overrides.yaml may change it). UNVERIFIED on the real rover.
#   The option is passed to every ROS node through CATERPILLAR_OVERRIDES (ros2_ws/.../common.py load_for), so brain and nodes see the same config.
# Old Nav2 setup back (NavFn + DWB): explorer.controller: dwb under `hardware: explorer:` in config/user_overrides.yaml (profiles.hardware says pursuit).
# `up hw` writes everything it prints to logs/ros_run/ros.log too (the lines FIELD_TEST.md tells you to look for).
# The stack folder is found from this file's location; CATERPILLAR_STACK is exported for the ROS launch files.
# Nothing here uses `pkill python`: stops are by process group (setsid), then by the exact command patterns in NAME_PATTERNS.

STACK_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$STACK_DIR/ros2_ws"
DISTRO="${ROS_DISTRO_WANTED:-jazzy}"
SLOT="${CATERPILLAR_SLOT:-0}"
case "$SLOT" in ''|*[!0-9]*) echo "CATERPILLAR_SLOT must be a whole number, got '$SLOT'" >&2; exit 2 ;; esac
SLOT=$((10#$SLOT))                                # "007" -> 7
SLOT_SUFFIX=""; [ "$SLOT" -gt 0 ] && SLOT_SUFFIX="_slot$SLOT"
export CATERPILLAR_SLOT="$SLOT"                   # every child inherits it: that is what the kill filter reads from /proc/<pid>/environ
PYLIB="${CATERPILLAR_PYLIB:-$HOME/.local/share/caterpillar-pylib}"
YOLO_ENV="${CATERPILLAR_YOLO_ENV:-$HOME/.local/share/caterpillar-yolo}"
OPENCV_VERSION="4.10.0.84"                       # numpy 1.x compatible (Ubuntu 24.04 ships numpy 1.26)
REALSENSE_VERSION="${CATERPILLAR_RS_VERSION:-2.59.2}"      # pyrealsense2 package and librealsense source: the same version on laptop and Jetson
# 42 = robot.yaml ros.domain_id: the same number on every machine that should talk; + slot keeps runs apart. A shell that exports the plain 42 (~/.bashrc)
# means "the normal domain", not "every slot in one domain".
[ "${ROS_DOMAIN_ID:-42}" = 42 ] && ROS_DOMAIN_ID=$((42 + SLOT))
export ROS_DOMAIN_ID
export CATERPILLAR_STACK="$STACK_DIR"
RUN_DIR="$HOME/.cache/caterpillar_ros$SLOT_SUFFIX"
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

# ------------------------------------------------------------------ run slots: only OUR processes
slot_of_pid() {   # prints the CATERPILLAR_SLOT in the environment of a process (unset = 0); prints nothing when it cannot be read
  local raw
  raw="$(tr '\0' '\n' < "/proc/$1/environ" 2>/dev/null)" || return 0
  [ -n "$raw" ] || return 0
  printf '%s\n' "$raw" | sed -n 's/^CATERPILLAR_SLOT=//p' | head -n 1 | grep . || echo 0
}

own_ancestors() {   # this script and every process above it: a shell or terminal whose command line mentions one of the names is not a ROS run
  local p=$$
  while [ -n "$p" ] && [ "$p" -gt 1 ]; do echo "$p"; p="$(ps -o ppid= -p "$p" 2>/dev/null | tr -d ' ')"; done
}

slot_pids() {   # pids of the processes that match ALIVE_PATTERN and belong to THIS slot (another slot's and unreadable ones are left alone)
  local pid s own
  own=" $(own_ancestors | tr '\n' ' ')"
  for pid in $(pgrep -f -- "$ALIVE_PATTERN" 2>/dev/null); do
    case "$own" in *" $pid "*) continue ;; esac
    s="$(slot_of_pid "$pid")"
    [ -n "$s" ] && [ $((10#$s)) -eq "$SLOT" ] && echo "$pid"
  done
  return 0
}

kill_slot() {   # SIGTERM to this slot's processes (the old `pkill -f` loop, but filtered)
  local pid
  for pid in $(slot_pids); do kill "$pid" 2>/dev/null || true; done
  return 0
}

# ------------------------------------------------------------------ stale build check
# colcon copies the packages (no symlink install): an edited node or Nav2 config does nothing until `build`. Compares file CONTENTS of the
# package sources with the installed copies (CR/LF differences and a first line "#!..." are ignored). Prints the differing files; exit 1 = stale.
build_stale_report() {   # args: src_dir install_dir
  python3 - "$1" "$2" <<'PY'
import glob
import os
import sys

src, inst = sys.argv[1], sys.argv[2]
SKIP = {"__pycache__", ".pytest_cache"}


def norm(path):
    data = open(path, "rb").read().replace(b"\r\n", b"\n")
    if data.startswith(b"#!"):
        data = data.split(b"\n", 1)[1] if b"\n" in data else b""
    return data


def files(root):
    for d, ds, fs in os.walk(root):
        ds[:] = sorted(x for x in ds if x not in SKIP)
        for f in sorted(fs):
            if not f.endswith((".pyc", ".pyo")):
                yield os.path.relpath(os.path.join(d, f), root)


stale = []
for pkg in sorted(os.listdir(src)):
    pdir, idir = os.path.join(src, pkg), os.path.join(inst, pkg)
    if not os.path.isfile(os.path.join(pdir, "package.xml")):
        continue
    if not os.path.isdir(idir):
        stale.append(f"{pkg}: not installed")
        continue
    share = os.path.join(idir, "share", pkg)
    pairs = [("package.xml", os.path.join(pdir, "package.xml"), os.path.join(share, "package.xml"))]
    pydir = os.path.join(pdir, pkg)
    if os.path.isfile(os.path.join(pdir, "setup.py")) and os.path.isdir(pydir):          # ament_python: the modules are copied
        found = glob.glob(os.path.join(idir, "lib", "python3*", "site-packages", pkg))
        dest = found[0] if found else os.path.join(idir, "lib", "python3", "site-packages", pkg)
        pairs += [(os.path.join(pkg, rel), os.path.join(pydir, rel), os.path.join(dest, rel)) for rel in files(pydir) if rel.endswith(".py")]
    for d in sorted(os.listdir(share)) if os.path.isdir(share) else []:                  # launch / config / rviz / urdf / meshes ...
        if os.path.isdir(os.path.join(pdir, d)) and os.path.isdir(os.path.join(share, d)):
            have = {os.path.splitext(r)[1] for r in files(os.path.join(share, d))}       # a source file of a kind that was never installed there is not a new one
            pairs += [(os.path.join(d, rel), os.path.join(pdir, d, rel), os.path.join(share, d, rel)) for rel in files(os.path.join(pdir, d))
                      if os.path.splitext(rel)[1] in have or os.path.exists(os.path.join(share, d, rel))]
    for name, a, b in pairs:
        if not os.path.exists(b):
            stale.append(f"{pkg}/{name.replace(os.sep, '/')}: not installed")
        elif norm(a) != norm(b):
            stale.append(f"{pkg}/{name.replace(os.sep, '/')}: differs from the installed copy")
for line in stale[:20]:
    print("  " + line)
if len(stale) > 20:
    print(f"  ... and {len(stale) - 20} more")
sys.exit(1 if stale else 0)
PY
}

require_fresh_build() {   # $1 = allow (true|false)
  local rep
  rep="$(build_stale_report "$WS/src" "$WS/install")" && return 0
  if [ "$1" = true ]; then warn "STALE build ($WS/install): the old copies run (--allow-stale). Differences:"; printf '%s\n' "$rep"; return 0; fi
  red "STALE build: the package sources differ from the installed copies in $WS/install, and the nodes run the INSTALLED copies:"
  printf '%s\n' "$rep"
  die "The build is OLD. Type:  cd $STACK_DIR && bash scripts/rover.sh build   then start again. (--allow-stale starts anyway, except on the real rover.)"
}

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
  { [ -d "$PYLIB/cv2" ] || [ -d "$PYLIB/pyrealsense2" ]; } && export PYTHONPATH="$PYLIB:$PYTHONPATH"     # prepend, keep what ROS set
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
import io, json, platform, sys, urllib.request, zipfile
dest, ver = sys.argv[1], sys.argv[2]
arch = platform.machine()                    # x86_64, or aarch64 = Jetson
data = json.load(urllib.request.urlopen(f"https://pypi.org/pypi/opencv-python-headless/{ver}/json", timeout=60))
whl = [u for u in data["urls"] if "manylinux" in u["filename"] and u["filename"].endswith(arch + ".whl")][0]
blob = urllib.request.urlopen(whl["url"], timeout=600).read()
zipfile.ZipFile(io.BytesIO(blob)).extractall(dest)
print("unpacked", whl["filename"])
PY
  # the tag detector: finds tags at 4 - 6 m that OpenCV's own misses (docs/TAG_BACKEND_COMPARE.md). --no-deps: numpy stays the one of Ubuntu
  python3 -m pip install --quiet --no-deps --upgrade --target "$PYLIB" pupil-apriltags || warn "pupil-apriltags could not be installed: the slower OpenCV tag detector is used"
  local cvv cvs
  # the new cv2 lives in $PYLIB, which only source_ros puts on PYTHONPATH: add it for this re-test
  export PYTHONPATH="$PYLIB${PYTHONPATH:+:$PYTHONPATH}"
  read -r cvv cvs <<<"$(cv_status)"
  if [ "$cvs" = "ok" ]; then green "OpenCV $cvv works now. Run:  bash scripts/rover.sh check"; else die "OpenCV is still $cvs ($cvv)."; fi
}

# ------------------------------------------------------------------ RealSense without building (Jetson: owner 2026-12-25, the build does not work there)
# What the installed package can do, one line "<state> <text>": missing | nocam | nodepth | noimu | ok. Opens no stream.
rs_status() {
  python3 - <<'PY' 2>/dev/null || echo "missing pyrealsense2 crashed while asking for the camera"
import glob
try:
    import pyrealsense2 as rs
    ver = getattr(rs, "__version__", "?")
    devs = list(rs.context().query_devices())
except Exception as e:
    print("missing", str(e).replace("\n", " ")[:200]); raise SystemExit
if not devs:
    usb = any(open(f).read().strip() == "8086" and open(f.replace("idVendor", "idProduct")).read().strip().startswith("0b")
              for f in glob.glob("/sys/bus/usb/devices/*/idVendor"))
    print("nocam", ver, "a RealSense is on USB but the package cannot open it" if usb else "no RealSense is plugged in"); raise SystemExit
d = devs[0]
name = d.get_info(rs.camera_info.name)
have = {p.stream_type() for s in d.query_sensors() for p in s.get_stream_profiles()}
if not {rs.stream.depth, rs.stream.color} <= have:
    print("nodepth", ver, name, "gives no depth or no colour")
elif name.lower().rstrip().endswith("i") and not {rs.stream.gyro, rs.stream.accel} <= have:
    print("noimu", ver, name, "gives colour and depth, but no IMU")
else:
    print("ok", ver, name)
PY
}

# User-space (RSUSB) build: talks to the camera over plain USB, so it needs no kernel patch, no CUDA and no viewer. Only the Python module, in $PYLIB.
build_realsense() {
  local src="${CATERPILLAR_RS_BUILD:-$HOME/.cache/caterpillar-librealsense}" jobs mem p miss=() out
  for p in git cmake g++ pkg-config libusb-1.0-0-dev libudev-dev libssl-dev python3-dev; do
    dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || miss+=("$p")
  done
  if [ ${#miss[@]} -gt 0 ]; then
    warn "needs sudo once, for: ${miss[*]}"
    sudo apt-get install -y "${miss[@]}" || die "could not install: ${miss[*]}"
  fi
  if [ ! -d "$src/v$REALSENSE_VERSION/.git" ]; then
    git -c advice.detachedHead=false clone -q --depth 1 --branch "v$REALSENSE_VERSION" https://github.com/IntelRealSense/librealsense.git "$src/v$REALSENSE_VERSION" \
      || die "could not download librealsense $REALSENSE_VERSION (no internet?)"
  fi
  # one compiler per 2 GB: an 8 GB Jetson that runs out of memory kills the compiler ("Killed", internal compiler error)
  mem="$(awk '/MemAvailable/ {print int($2 / 2000000)}' /proc/meminfo)"; jobs="$(nproc)"
  [ "$mem" -lt "$jobs" ] && jobs="$mem"; [ "$jobs" -lt 1 ] && jobs=1
  echo "Building librealsense $REALSENSE_VERSION without the kernel driver, $jobs compiler(s) at a time. This takes a while; running it again goes on where it stopped."
  cmake -S "$src/v$REALSENSE_VERSION" -B "$src/build" -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON -DBUILD_SHARED_LIBS=OFF -DBUILD_PYTHON_BINDINGS=ON \
    -DPYTHON_EXECUTABLE="$(command -v python3)" -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_GLSL_EXTENSIONS=OFF \
    -DBUILD_UNIT_TESTS=OFF -DBUILD_WITH_CUDA=OFF -DCHECK_FOR_UPDATES=OFF -DENABLE_STATS=OFF > "$src/cmake.log" 2>&1 || { tail -n 15 "$src/cmake.log"; die "cmake failed: $src/cmake.log"; }
  cmake --build "$src/build" --target pyrealsense2 -j "$jobs" > "$src/build.log" 2>&1 || { grep -iE "error|killed" "$src/build.log" | tail -n 10; die "the build failed: $src/build.log"; }
  out="$(find "$src" -name 'pyrealsense2*.so' \( -type f -o -type l \) | head -n 1)"
  [ -n "$out" ] || die "the build made no Python module: $src/build.log"
  rm -rf "$PYLIB/pyrealsense2.new"; mkdir -p "$PYLIB/pyrealsense2.new"
  cp -L "$out" "$PYLIB/pyrealsense2.new/" && cp "$src/v$REALSENSE_VERSION/wrappers/python/pyrealsense2/__init__.py" "$PYLIB/pyrealsense2.new/" || die "could not copy the module to $PYLIB"
  if [ -d "$PYLIB/pyrealsense2" ]; then rm -rf "$PYLIB/pyrealsense2.old"; mv "$PYLIB/pyrealsense2" "$PYLIB/pyrealsense2.old"; fi
  mv "$PYLIB/pyrealsense2.new" "$PYLIB/pyrealsense2"
}

cmd_fix_realsense() {   # [--build]
  local st
  mkdir -p "$PYLIB" || die "cannot create $PYLIB"
  export PYTHONPATH="$PYLIB${PYTHONPATH:+:$PYTHONPATH}"
  if [ "${1:-}" = "--build" ]; then build_realsense
  else
    # --only-binary: pip never starts a build of its own. Intel has packages for Python 3.10 (JetPack 6) and 3.12 (Ubuntu 24.04), Intel / AMD and ARM
    python3 -m pip install --quiet --no-deps --upgrade --only-binary=:all: --target "$PYLIB" "pyrealsense2==$REALSENSE_VERSION.*" \
      || die "no ready-made package for this Python ($(python3 -V 2>&1)) or no internet. Without it:  bash scripts/rover.sh fix-realsense --build"
  fi
  st="$(rs_status | tail -n 1)"
  case "$st" in
    ok*) green "RealSense works: ${st#ok }" ;;
    nocam*"no RealSense is plugged in"*) green "RealSense package installed (${st#nocam })."; warn "Plug the camera into a USB 3 port and run this again: only then it is tested." ;;
    noimu*) warn "RealSense: ${st#noimu }. The rover then uses the BNO055 for the IMU. To get the camera's own IMU:  bash scripts/rover.sh fix-realsense --build" ;;
    *) if [ "${1:-}" = "--build" ]; then die "RealSense still does not work: $st. Check the USB 3 cable and port, and the udev rule (scripts/install_ubuntu.sh, step 5)."
       else die "RealSense does not work with the ready-made package: $st. First replug the camera; then, without the kernel driver:  bash scripts/rover.sh fix-realsense --build"; fi ;;
  esac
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
      else warn "  WARN  python module $m missing (needed for the real rover): bash scripts/rover.sh $([ "$m" = pyrealsense2 ] && echo fix-realsense || echo fix-opencv)"; warned=1; fi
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
# Prints why the generated folder ros2_ws/build cannot be built on; nothing = fine. Two known cases, both after copying a work tree with old build
# output or changing the way of building: CMake remembers another source folder; or it remembers a build with links, but the link is a real
# folder now ("failed to create symbolic link ... existing path cannot be removed: Is a directory", first native Ubuntu build 2026-12-25).
build_leftovers() {   # args: build_dir src_dir
  local c pkg home py
  for c in "$1"/*/CMakeCache.txt; do
    [ -f "$c" ] || continue
    pkg="$(basename "$(dirname "$c")")"
    home="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$c")"
    [ "$home" = "$2/$pkg" ] || echo "$c was made for $home"
    py="$1/$pkg/ament_cmake_python/$pkg/$pkg"
    if grep -Eqi '^AMENT_CMAKE_SYMLINK_INSTALL:[A-Z]+=(ON|1|TRUE|YES)$' "$c" && [ -d "$py" ] && [ ! -L "$py" ]; then echo "$py is a folder, a link is expected"; fi
  done
  return 0
}

cmd_build() {
  [ -d "$WS/src" ] || die "no workspace at $WS (the packages are written in ros2_ws/src)"
  local old; old="$(build_leftovers "$WS/build" "$WS/src")"
  if [ -n "$old" ]; then
    warn "left over from another build, removing the generated folders $WS/build and $WS/install first:"; printf '  %s\n' "$old"
    rm -rf -- "$WS/build" "$WS/install"
  fi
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
  if [ "${STARTED_WEBOTS:-false}" = true ]; then
    STARTED_WEBOTS=false
    if is_native_linux; then rm -f "$WEBOTS_PID_FILE"; else win_rover webots-stop; fi   # native: its process group is in CHILD_PGS below
  fi
  if [ ${#CHILD_PGS[@]} -gt 0 ]; then
    echo; echo "Stopping the ROS run (SIGINT, then SIGKILL after 8 s) ..."
    stop_groups "${CHILD_PGS[@]}"
  fi
  rm -f "$PIDS_FILE"
}

# ------------------------------------------------------------------ Webots lives on Windows: reach it from WSL through rover.ps1
WEBOTS_PID_FILE="$STACK_DIR/logs/ros_run/webots$SLOT_SUFFIX.pid"
powershell_exe() {
  command -v powershell.exe 2>/dev/null || { [ -x /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe ] && echo /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe; }
}
win_rover() {   # run scripts/rover.ps1 on the Windows side
  local ps; ps="$(powershell_exe)"; [ -n "$ps" ] || return 1
  "$ps" -NoProfile -ExecutionPolicy Bypass -File "$(wslpath -w "$STACK_DIR/scripts/rover.ps1")" "$@" < /dev/null
}

# Native Linux (Ubuntu / Jetson, no WSL): Webots runs on this machine. Nothing below calls powershell.exe / wslpath here.
is_native_linux() { [ "$(uname -s)" = Linux ] && ! grep -qi microsoft /proc/version 2>/dev/null; }

webots_native_start() {   # args: world headless(true|false) stage(N or empty)
  local world="$1" headless="$2" stage="$3" exe="${WEBOTS_EXE:-}"
  [ -n "$exe" ] || exe="$(command -v webots 2>/dev/null || true)"
  if [ -z "$exe" ] || [ ! -f "$exe" ]; then
    die "Webots is not installed here: no WEBOTS_EXE and no 'webots' on PATH. Install Webots for Linux (or set WEBOTS_EXE), or run the simulator instead:  bash scripts/rover.sh up sim"
  fi
  # tools/webots_run.py is the launcher the Windows side uses too: world copy, controller env, headless flags (webots_run: in robot.yaml)
  local wa=(python3 -u tools/webots_run.py --world "$world" --keep-open --realtime --env CATERPILLAR_IO_SERVER=1)
  [ "$headless" = true ] || wa+=(--render)
  [ -n "$stage" ] && wa+=(--stage "$stage")
  mkdir -p "$(dirname "$WEBOTS_PID_FILE")"
  STARTED_WEBOTS=true
  echo "Starting Webots natively ($exe): ${wa[*]}"
  start_group webots "${wa[@]}"
  echo "$LAST_PG" > "$WEBOTS_PID_FILE"
}

# ------------------------------------------------------------------ --floor-map: the config of ONE run, as JSON for CATERPILLAR_OVERRIDES
# Pure text (no python): tests/test_hw_explorer_path.py runs this function. Keys are those of robot.yaml (terrain.use.*, terrain.route, explorer.*).
floor_map_overrides() {   # $1 = record | steer
  case "$1" in
    record) printf '%s' '{"terrain":{"use":{"planner":false,"safety":false,"speed":false},"route":{"enabled":false}}}' ;;
    steer)  printf '%s' '{"explorer":{"controller":"pursuit","odom_source":"fused"},"terrain":{"enabled":true,"use":{"planner":true,"safety":true,"speed":true},"route":{"enabled":true}}}' ;;
    *)      return 1 ;;
  esac
}

# What the explorer nodes will load (the same functions the launch file calls). Exit 1 = this config cannot start (reason printed).
# $1 = source (sim|webots|hw), $2 = stage or -1, $3 = floor map (record|steer|"")
explorer_summary() {
  python3 - "$1" "$2" "$3" <<'PY'
import os
import sys

source, stage, fm = sys.argv[1], int(sys.argv[2]), sys.argv[3]
sys.path.insert(0, os.path.join(os.environ["CATERPILLAR_STACK"], "ros2_ws", "src", "caterpillar_ros"))
from caterpillar_ros import common, params
try:
    cfg, _ov, _lc = common.load_for(source, stage)
    blocks = params.explorer_blocks(cfg)
except Exception as e:
    print(f"EXPLORER CONFIG ERROR: {e}")
    print("  The depth camera (depth.enabled) or the LiDAR (features.lidar) must be on, in config/user_overrides.yaml under the profile of this run.")
    sys.exit(1)
t, use, ex = cfg["terrain"], cfg["terrain"]["use"], cfg["explorer"]
depth, lidar = params.range_sensors(cfg)
mode = "RealSense + LiDAR" if depth and lidar else "RealSense only" if depth else "LiDAR only"
steers = bool(use["planner"] or use["safety"] or use["speed"] or t["route"]["enabled"])
names = {"pursuit": "Smac 2D planner + Regulated Pure Pursuit", "dwb": "NavFn planner + DWB (the old setup)"}
print(f"EXPLORER SETUP (source {source}, stage {cfg['stage']}):")
print(f"  sensors        : {mode}  (depth.enabled {depth}, features.lidar {lidar})")
print(f"  Nav2           : {names[params.explorer_controller(cfg)]}  (explorer.controller {ex['controller']})")
print(f"  odom_source    : {ex['odom_source']}   Nav2 plans in frame: {params.plan_frame(cfg)}")
print(f"  floor map      : enabled {t['enabled']}, " + ("STEERS (use.planner %s, safety %s, speed %s, route %s)" % (
    use["planner"], use["safety"], use["speed"], t["route"]["enabled"]) if steers else "records and shows only (use.* false, route off)"))
print(f"  Nav2 map layer : {'floor map (terrain layer)' if params.terrain_layer_on(cfg) else 'RTAB-Map grid' if not params.clean_map(cfg) else 'core SLAM grid (LiDAR only)'}")
print(f"  blocks         : {' '.join(sorted(blocks))}")
if fm == "steer" and not (params.terrain_layer_on(cfg) and t["route"]["enabled"]):
    print("EXPLORER CONFIG ERROR: --floor-map steer needs the depth camera and terrain.enabled (the floor map is built from depth): switch depth.enabled on.")
    sys.exit(1)
PY
}

# ------------------------------------------------------------------ up
cmd_up() {
  local mode="${1:-}"; shift || true
  case "$mode" in sim|webots|hw|monitor) ;; *) die "usage: rover.sh up <sim|webots|hw|monitor> [options]" ;; esac
  local nav=explorer rviz=true gui=true server=true stage="" maxpwm="" ai="" headless=false web=true world=lunar_arena stale_ok=false floor_map= comp=false
  while [ $# -gt 0 ]; do
    case "$1" in
      --nav) nav="${2:-}"; shift 2 ;;
      --world) world="${2:-}"; shift 2 ;;           # webots: the world name (worlds/<name>.wbt)
      --no-rviz) rviz=false; shift ;;
      --no-gui) gui=false; shift ;;
      --no-server) server=false; shift ;;
      --headless) headless=true; shift ;;           # webots: no 3D view
      --no-dashboard) web=false; shift ;;           # no calibration website
      --allow-stale) stale_ok=true; shift ;;        # start although the installed copies differ from the sources (not for evaluations)
      --floor-map) floor_map="${2:-}"; shift 2 ;;     # record | steer, one run only (needs --nav explorer)
      --stage) stage="${2:-}"; shift 2 ;;
      --max-pwm) maxpwm="${2:-}"; shift 2 ;;
      --no-walls) export CATERPILLAR_NO_WALLS=1; shift ;;    # competition run: the arena walls are used for nothing
      --bot) export CATERPILLAR_BOT="${2:-}"; shift 2 ;;     # hw: another robot of robot.yaml bots:, e.g. testbot
      --comp) comp=true; export CATERPILLAR_NO_WALLS=1; shift ;;   # competition start: no walls, and tools/comp_preflight.py must say GO
      --ai) ai="${2:-}"; shift 2 ;;                 # run the AI advisor here: --ai ollama:qwen2.5vl:3b | mock
      *) die "unknown option: $1" ;;
    esac
  done
  case "$nav" in native|nav2|explorer) ;; *) die "--nav must be native, nav2 or explorer" ;; esac
  # The default (2026-12-25): Nav2 with Smac 2D + Regulated Pure Pursuit on our 3D floor map. The floor map steers, in the
  # simulators (set below) and on the real rover (profiles.hardware). For one run without: --floor-map record. Back to our own planner: --nav native. Back to NavFn + DWB: explorer.controller: dwb.
  if [ "$nav" = explorer ] && [ -z "$floor_map" ] && [ -z "${CATERPILLAR_OVERRIDES:-}" ] && { [ "$mode" = sim ] || [ "$mode" = webots ]; }; then
    export CATERPILLAR_OVERRIDES="$(floor_map_overrides steer | sed 's/^{/{"depth":{"enabled":true},/')"
  fi
  if [ -n "$floor_map" ]; then
    floor_map_overrides "$floor_map" >/dev/null || die "--floor-map must be record or steer, got '$floor_map'"
    [ "$nav" = explorer ] && [ "$mode" != monitor ] || die "--floor-map needs --nav explorer (and not the monitor mode)"
    [ -z "${CATERPILLAR_OVERRIDES:-}" ] || die "--floor-map and the environment variable CATERPILLAR_OVERRIDES are both set: use one of them"
    export CATERPILLAR_OVERRIDES="$(floor_map_overrides "$floor_map")"
  fi
  if [ "$mode" = hw ]; then
    export CATERPILLAR_BOT="${CATERPILLAR_BOT-final}"     # the competition bot unless another is named (--bot testbot; --bot "" = the plain hardware profile)
    [ "$stale_ok" = false ] || die "--allow-stale is not allowed on the real rover: type  cd $STACK_DIR && bash scripts/rover.sh build"
    [ -f "${CATERPILLAR_CONFIG_DIR:-$STACK_DIR/config}/user_overrides.yaml" ] \
      || die "No settings file for this rover (config/user_overrides.yaml): the motors could run the wrong way round. Type:  cd $STACK_DIR && cp -n config/user_overrides.field.yaml config/user_overrides.yaml"
    mkdir -p "$STACK_DIR/logs/ros_run"      # everything below is also written to ros.log; tee ignores Ctrl+C so that it outlives the shutdown messages
    exec > >(trap '' INT; exec tee -a "$STACK_DIR/logs/ros_run/ros$SLOT_SUFFIX.log") 2>&1
  fi
  [ -d "$WS/src/caterpillar_description" ] || die "no workspace at $WS"
  if [ ! -f "$WS/install/setup.bash" ]; then
    echo "The workspace is not built yet: building it first."
    cmd_build || die "build failed"
  fi
  require_fresh_build "$stale_ok"
  source_ros
  require_cv
  if [ "$comp" = true ]; then
    python3 "$STACK_DIR/tools/comp_preflight.py" || die "Competition preflight: NO-GO (see above). Nothing was started."
  fi
  if [ "$nav" = explorer ] && [ "$mode" != monitor ]; then
    explorer_summary "$mode" "${stage:--1}" "$floor_map" || die "The explorer cannot start with this config (see above). Nothing was started."
    [ -n "$floor_map" ] && warn "--floor-map $floor_map: for THIS run only, nothing is saved. UNVERIFIED on the real rover."
  fi
  if [ "$mode" = hw ] && [ "$nav" = explorer ] && [ "$floor_map" != record ]; then warn "The floor map may STEER this run (UNVERIFIED on the real rover). First drives: add --floor-map record."; fi
  if [ "$mode" = hw ]; then warn "REAL ROVER: wheels raised, power cut-off in reach. Nothing moves until you press Start."; fi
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
    if is_native_linux; then
      webots_native_start "$world" "$headless" "$stage"
    elif [ -n "$(powershell_exe)" ]; then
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
  echo "Processes (slot $SLOT):"
  local mine; mine="$(slot_pids | paste -sd, -)"
  if [ -n "$mine" ]; then ps -o pid=,args= -p "$mine"; else echo "  none"; fi
}

cmd_down() {
  local pgs=()
  while read -r pg; do [ -n "$pg" ] && pgs+=("$pg"); done < <(recorded_groups)
  if [ ${#pgs[@]} -gt 0 ]; then
    stop_groups "${pgs[@]}"
  fi
  rm -f "$PIDS_FILE"
  if [ -f "$WEBOTS_PID_FILE" ]; then
    if is_native_linux; then
      local wpg; wpg="$(cat "$WEBOTS_PID_FILE")"
      case "$wpg" in ''|*[!0-9]*) ;; *) stop_groups "$wpg" ;; esac
      rm -f "$WEBOTS_PID_FILE"
    else
      win_rover webots-stop
    fi
  fi
  kill_slot                                   # only the processes of THIS slot: another slot's run keeps going
  sleep 1
  local mine; mine="$(slot_pids | paste -sd, -)"
  if [ -n "$mine" ]; then
    warn "still running (slot $SLOT):"; ps -o pid=,args= -p "$mine"
    return 1
  fi
  green "down: no ROS run processes left (slot $SLOT)"
}

# ------------------------------------------------------------------ calibrate: the steps that move the rover need the boards in one process
cmd_calibrate() {
  local stage=6
  export CATERPILLAR_BOT="${CATERPILLAR_BOT-final}"     # the competition bot unless another is named
  while [ $# -gt 0 ]; do
    case "$1" in
      --stage) stage="${2:-}"; shift 2 ;;
      --bot) export CATERPILLAR_BOT="${2:-}"; stage=5; shift 2 ;;
      *) die "usage: rover.sh calibrate [--stage N] [--bot testbot]" ;;
    esac
  done
  [ -d "$PYLIB" ] && export PYTHONPATH="$PYLIB${PYTHONPATH:+:$PYTHONPATH}"
  cmd_down || die "ROS is still running and holds the boards: not starting the calibration"
  green "Calibration: http://127.0.0.1:8765, Self-test tab. Wheels raised, power cut-off in reach."
  warn "Press 'Save fixes' before you stop this with Ctrl-C: values that are not saved are lost. Then: bash scripts/rover.sh up hw --nav native"
  if [ -n "${CATERPILLAR_BOT:-}" ]; then exec python3 main_real.py --stage "$stage" --mode debug; fi      # its own sensors, from robot.yaml bots:
  exec python3 main_real.py --stage "$stage" --mode debug --camera-source realsense --depth
}

usage() { awk 'NR > 1 && /^#/ { print; next } NR > 1 { exit }' "${BASH_SOURCE[0]}"; }     # the header comment

main() {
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
    fix-realsense) cmd_fix_realsense "${2:-}" ;;
    setup-yolo) cmd_setup_yolo ;;
    help|-h|--help) usage ;;
    *)          usage; exit 2 ;;
  esac
}

# `source scripts/rover.sh` only defines the functions (tests/test_zone_slots.py); running it does the work
if [ "${BASH_SOURCE[0]}" = "$0" ]; then main "$@"; fi
