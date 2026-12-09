#!/usr/bin/env bash
# One-line helper for running the Caterpillar ROS 2 stack inside WSL (Ubuntu 24.04 + ROS 2 Jazzy).
#
#   bash scripts/ros_wsl.sh check          what is installed, what is missing, and the exact fix
#   bash scripts/ros_wsl.sh fix-opencv     no sudo: download a newer OpenCV for this stack (Ubuntu's 4.6 crashes it)
#   bash scripts/ros_wsl.sh wrapper        the rover side on the SIMULATOR (nothing moves until the GUI sends start)
#   bash scripts/ros_wsl.sh gui            the operator window (shows on the Windows desktop through WSLg)
#   bash scripts/ros_wsl.sh preflight      read-only health check of the running system (7 lines, PASS / WARN / FAIL)
#   bash scripts/ros_wsl.sh stop           stop the wrapper and the GUI
#
# Run it from anywhere inside WSL; it finds the repo from its own location. Nothing here needs sudo.
# Full guide with pictures of what you should see: ROS_HOWTO.md
#
# Why this exists: it fixed three real problems found on 2026-12-10 (see ROS_HOWTO.md, Troubleshooting):
#   1. Ubuntu 24.04's OpenCV is 4.6; the stack needs >= 4.7 and SEGFAULTS (no message) on 4.6.
#   2. ROS's own setup.bash fails under `set -u`; this script does not use it.
#   3. Exporting PYTHONPATH without keeping ROS's value hides rclpy; this script prepends.

STACK_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DISTRO="${ROS_DISTRO_WANTED:-jazzy}"
PYLIB="${CATERPILLAR_PYLIB:-$HOME/.local/share/caterpillar-pylib}"      # a newer OpenCV lives here after fix-opencv
OPENCV_VERSION="4.10.0.84"                                               # numpy 1.x compatible (Ubuntu 24.04 ships numpy 1.26)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"                              # must be the same on every machine that should talk

red()   { printf '\033[31m%s\033[0m\n' "$*"; }
green() { printf '\033[32m%s\033[0m\n' "$*"; }
warn()  { printf '\033[33m%s\033[0m\n' "$*"; }

need_wsl_or_ubuntu() {
  [ -r /etc/os-release ] || { red "This is not Ubuntu (no /etc/os-release). Open WSL first:  wsl -d cac-jazzy"; exit 2; }
}

source_ros() {
  if [ ! -f "/opt/ros/$DISTRO/setup.bash" ]; then
    red "ROS 2 $DISTRO is not installed in this Ubuntu (no /opt/ros/$DISTRO)."
    echo "  Use the distro that has it:  wsl -d cac-jazzy        (see ROS_HOWTO.md, step 1)"
    exit 2
  fi
  # shellcheck disable=SC1090
  source "/opt/ros/$DISTRO/setup.bash"                                   # NOT under `set -u`: it breaks
  [ -d "$PYLIB/cv2" ] && export PYTHONPATH="$PYLIB:$PYTHONPATH"         # prepend, keep what ROS set
  cd "$STACK_DIR" || exit 2
}

cv_status() {   # prints "<version> <ok|CRASH|missing>"; the aruco call is tried in a child process, because the bad OpenCV segfaults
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

cmd_check() {
  need_wsl_or_ubuntu
  local bad=0
  . /etc/os-release
  echo "Ubuntu:   $PRETTY_NAME"
  [ "${VERSION_ID:-}" = "24.04" ] && green "  PASS  Ubuntu 24.04 (what ROS 2 Jazzy needs)" || { warn "  WARN  this is not 24.04; Jazzy needs 24.04 (Humble needs 22.04)"; }
  if [ -f "/opt/ros/$DISTRO/setup.bash" ]; then green "  PASS  ROS 2 $DISTRO is installed"; else red "  FAIL  ROS 2 $DISTRO not installed here. Use:  wsl -d cac-jazzy"; bad=1; fi
  source_ros 2>/dev/null || true
  for m in rclpy numpy yaml serial tkinter PIL; do
    python3 -c "import $m" 2>/dev/null && green "  PASS  python module $m" || { red "  FAIL  python module $m is missing:  sudo apt install python3-tk python3-pil python3-numpy python3-yaml python3-serial"; bad=1; }
  done
  read -r cvv cvs <<<"$(cv_status)"
  if [ "$cvs" = "ok" ]; then green "  PASS  OpenCV $cvv (the stack needs 4.7 or newer)"
  else red "  FAIL  OpenCV $cvv is $cvs: the stack CRASHES with it (no error message). Fix, no sudo needed:  bash scripts/ros_wsl.sh fix-opencv"; bad=1; fi
  if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then green "  PASS  a display is available (WSLg), the GUI window can open"; else warn "  WARN  no DISPLAY: the GUI window cannot open. In PowerShell run:  wsl --update   then   wsl --shutdown   and open WSL again"; fi
  echo "ROS_DOMAIN_ID = $ROS_DOMAIN_ID (same number on every machine that should see each other)"
  [ $bad = 0 ] && green "ALL GOOD. Next:  bash scripts/ros_wsl.sh wrapper   (then, in a second WSL window)   bash scripts/ros_wsl.sh gui" || red "Fix the FAIL lines above, then run check again."
  return $bad
}

cmd_fix_opencv() {
  need_wsl_or_ubuntu
  echo "Downloading opencv-python-headless $OPENCV_VERSION (about 50 MB) into $PYLIB ..."
  mkdir -p "$PYLIB" || exit 2
  python3 - "$PYLIB" "$OPENCV_VERSION" <<'PY' || { red "Download failed (no internet in WSL?). Try again, or ask for help with the message above."; exit 2; }
import io, json, sys, urllib.request, zipfile
dest, ver = sys.argv[1], sys.argv[2]
data = json.load(urllib.request.urlopen(f"https://pypi.org/pypi/opencv-python-headless/{ver}/json", timeout=60))
whl = [u for u in data["urls"] if "manylinux" in u["filename"] and "x86_64" in u["filename"]][0]
blob = urllib.request.urlopen(whl["url"], timeout=600).read()
zipfile.ZipFile(io.BytesIO(blob)).extractall(dest)
print("unpacked", whl["filename"])
PY
  source_ros
  read -r cvv cvs <<<"$(cv_status)"
  [ "$cvs" = "ok" ] && green "OpenCV $cvv works now. Run:  bash scripts/ros_wsl.sh check" || { red "OpenCV is still $cvs ($cvv)."; exit 1; }
}

require_cv() {
  read -r cvv cvs <<<"$(cv_status)"
  if [ "$cvs" != "ok" ]; then
    red "OpenCV $cvv is $cvs: the stack would crash with a bare 'Segmentation fault'."
    echo "  Fix (no sudo):  bash scripts/ros_wsl.sh fix-opencv"
    exit 2
  fi
}

cmd_wrapper() { source_ros; require_cv; echo "Starting the rover side on the SIMULATOR. Nothing moves until the GUI sends start. Stop with Ctrl+C."; exec python3 -u -m ros.wrapper_node --source sim --stage "${1:-6}"; }
cmd_gui()     { source_ros; require_cv; echo "Starting the operator window (it opens on the Windows desktop). Close the window or press Ctrl+C to stop."; exec python3 -u -m ros.gui; }
cmd_preflight() { source_ros; exec python3 -m ros.preflight --role laptop --distro "$DISTRO"; }
cmd_stop()    { pkill -f "ros.wrapper_node" && echo "wrapper stopped" || echo "wrapper was not running"; pkill -f "ros.gui" && echo "GUI stopped" || echo "GUI was not running"; }

case "${1:-help}" in
  check)      cmd_check ;;
  fix-opencv) cmd_fix_opencv ;;
  wrapper)    shift; cmd_wrapper "$@" ;;
  gui)        cmd_gui ;;
  preflight)  cmd_preflight ;;
  stop)       cmd_stop ;;
  *)          sed -n '2,12p' "$0" ;;
esac
