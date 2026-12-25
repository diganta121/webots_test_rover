#!/usr/bin/env bash
# install_ubuntu.sh: set up a native Ubuntu 24.04 machine (laptop or Jetson Orin Nano, JetPack 6) for the Caterpillar rover stack:
# ROS 2 Jazzy + the Nav2 / RTAB-Map / RealSense packages, serial and camera permissions (udev), the Python venv, and the rover's settings file if there is none. LF line endings.
# Idempotent: every step checks first and does nothing when it is already done. Needs sudo for a few steps (listed before they run).
#
#   bash scripts/install_ubuntu.sh --dry-run    # print every action, change nothing (read-only checks still run)
#   bash scripts/install_ubuntu.sh --yes        # run without the confirmation prompt (apt -y)
#   bash scripts/install_ubuntu.sh              # asks once before changing anything
#
# Environment (all optional; defaults shown):
#   ROS_DISTRO_WANTED  jazzy
#   ROS_APT_KEY_URL    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key   (same variables as setup_ros_wsl.sh)
#   ROS_APT_REPO_URL   http://packages.ros.org/ros2/ubuntu
#   CATERPILLAR_VENV   <stack>/.venv     the Python venv (Jetson: created with --system-site-packages, so JetPack's OpenCV/TensorRT show)
#
# Not done here (print a reminder): the ROS 2 workspace build (bash scripts/rover.sh build), fix-opencv (rover.sh), the YOLO runtime
# (rover.sh setup-yolo), and the Jetson-only torch / ultralytics wheels (JETSON.md). Those need network or a long build.

set -u

STACK_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_WANTED="${ROS_DISTRO_WANTED:-jazzy}"
ROS_APT_KEY_URL="${ROS_APT_KEY_URL:-https://raw.githubusercontent.com/ros/rosdistro/master/ros.key}"
ROS_APT_REPO_URL="${ROS_APT_REPO_URL:-http://packages.ros.org/ros2/ubuntu}"
VENV="${CATERPILLAR_VENV:-$STACK_DIR/.venv}"
KEYRING=/usr/share/keyrings/ros-archive-keyring.gpg
SOURCES=/etc/apt/sources.list.d/ros2.list
UDEV_RULES=/etc/udev/rules.d/99-caterpillar-rover.rules

DRY=0
ASSUME_YES=0

# ROS packages (the names rover.sh check and the bringup need, plus the optional sensors). Missing ones are installed only when apt has them.
ROS_PKGS=(
  navigation2 nav2-bringup spatio-temporal-voxel-layer rtabmap-ros realsense2-camera librealsense2
  tf2-ros compressed-image-transport xacro joint-state-publisher robot-state-publisher rviz2
)
# Plain Ubuntu packages for the stack (no OpenCV: the stack needs a newer one than Ubuntu ships, see rover.sh fix-opencv).
SYS_PKGS=(
  locales curl gnupg lsb-release software-properties-common ros-dev-tools
  python3-pip python3-venv python3-dev python3-numpy python3-yaml python3-serial python3-pil
  build-essential cmake
)

say()  { printf '\n== %s\n' "$*"; }
info() { printf '  %s\n' "$*"; }
warn() { printf '  WARN  %s\n' "$*"; }
red()  { printf '\033[31m%s\033[0m\n' "$*"; }
die()  { red "$*"; exit 2; }

usage() { sed -n '2,20p' "$0"; }

# Run a command, or print it with --dry-run. $SUDO is "sudo" only for the steps that need it (announced by need_sudo).
act() {
  if [ "$DRY" = 1 ]; then printf '  [dry-run] %s\n' "$*"; return 0; fi
  "$@"
}

# Print that the next step needs sudo (the user sees it before the password prompt).
need_sudo() { [ -n "$SUDO" ] && info "needs sudo: $*"; return 0; }

while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) DRY=1; shift ;;
    --yes|-y) ASSUME_YES=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown option: $1 (see --help)" ;;
  esac
done

if [ "$(id -u)" -eq 0 ]; then SUDO=""; else SUDO="sudo"; fi
[ "$DRY" = 1 ] && say "DRY RUN: nothing will be changed (read-only checks run for real)"

# ------------------------------------------------------------------ 0. the machine
say "0. this machine"
if [ "$(uname -s)" != Linux ]; then
  if [ "$DRY" = 1 ]; then warn "not Linux (this is $(uname -s)): the plan below is for Ubuntu 24.04; nothing runs here"
  else die "Linux only (this is $(uname -s)). On Windows use scripts/rover.ps1 with WSL."; fi
fi
if grep -qi microsoft /proc/version 2>/dev/null; then
  warn "this is WSL: it works, but the udev and dialout steps do nothing useful here (use setup_ros_wsl.sh for WSL)"
fi
OS_ID=""; OS_VERSION=""; OS_NAME="unknown"; OS_CODENAME=""
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  OS_ID="${ID:-}"; OS_VERSION="${VERSION_ID:-}"; OS_NAME="${PRETTY_NAME:-unknown}"; OS_CODENAME="${VERSION_CODENAME:-}"
fi
info "OS: $OS_NAME"
if [ "$OS_ID" = ubuntu ] && [ "$OS_VERSION" = 24.04 ]; then
  info "PASS  Ubuntu 24.04 (ROS 2 Jazzy's platform)"
else
  warn "this is not Ubuntu 24.04 (found '$OS_NAME'). Jazzy is built for 24.04; continuing may fail at the apt steps."
  if [ "$DRY" = 0 ] && [ "$ASSUME_YES" = 0 ]; then
    if [ -t 0 ]; then read -r -p "  continue anyway? [y/N] " ans; else ans=""; fi
    case "$ans" in y|Y|yes) ;; *) die "stopped: not Ubuntu 24.04" ;; esac
  fi
fi

IS_JETSON=0
if [ -f /etc/nv_tegra_release ]; then IS_JETSON=1; info "PASS  Jetson detected (/etc/nv_tegra_release): the venv uses --system-site-packages"
else info "not a Jetson: a normal venv"; fi

ARCH="$(dpkg --print-architecture 2>/dev/null || echo unknown)"
info "architecture: $ARCH"

if [ "$DRY" = 0 ] && [ "$ASSUME_YES" = 0 ]; then
  if [ -t 0 ]; then
    echo
    read -r -p "This changes the system (apt, groups, udev) and creates $VENV. Continue? [y/N] " ans
    case "$ans" in y|Y|yes) ;; *) die "stopped by the user: nothing changed" ;; esac
  else
    die "no terminal to confirm on: run again with --yes (or --dry-run to see the plan)"
  fi
fi

# ------------------------------------------------------------------ 1. base packages
say "1. base packages"
missing_sys=()
for p in "${SYS_PKGS[@]}"; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || missing_sys+=("$p")
done
if [ ${#missing_sys[@]} -eq 0 ]; then
  info "already installed: ${SYS_PKGS[*]}"
else
  info "to install: ${missing_sys[*]}"
  need_sudo "apt-get update and install"
  act $SUDO apt-get update
  act $SUDO apt-get install -y "${missing_sys[@]}"
fi

# ------------------------------------------------------------------ 2. ROS 2 apt repository (the same source as setup_ros_wsl.sh)
say "2. ROS 2 $ROS_DISTRO_WANTED apt repository"
if [ "$OS_CODENAME" != "noble" ] && [ "$DRY" = 0 ]; then
  warn "Jazzy packages are for Ubuntu noble (24.04); this system reports '${OS_CODENAME:-none}'"
fi
if [ -s "$KEYRING" ]; then
  info "key already present: $KEYRING"
else
  need_sudo "download the ROS key to $KEYRING"
  if [ "$DRY" = 1 ]; then printf '  [dry-run] %s curl -sSL %s -o %s\n' "$SUDO" "$ROS_APT_KEY_URL" "$KEYRING"
  else $SUDO curl -sSL "$ROS_APT_KEY_URL" -o "$KEYRING" || die "could not download the ROS key (network?)"; fi
fi
REPO_LINE="deb [arch=${ARCH} signed-by=${KEYRING}] ${ROS_APT_REPO_URL} ${OS_CODENAME:-noble} main"
if [ -f "$SOURCES" ] && [ "$(cat "$SOURCES")" = "$REPO_LINE" ]; then
  info "source already present: $SOURCES"
else
  need_sudo "write $SOURCES"
  if [ "$DRY" = 1 ]; then printf '  [dry-run] write "%s" to %s\n' "$REPO_LINE" "$SOURCES"
  else echo "$REPO_LINE" | $SUDO tee "$SOURCES" >/dev/null || die "could not write $SOURCES"; fi
  act $SUDO apt-get update
fi

# ------------------------------------------------------------------ 3. ROS packages (only those apt knows about)
say "3. ROS 2 $ROS_DISTRO_WANTED packages"
ros_missing=()
for p in "${ROS_PKGS[@]}"; do
  pkg="ros-${ROS_DISTRO_WANTED}-${p}"
  if [ "$DRY" = 1 ]; then ros_missing+=("$pkg"); continue; fi          # apt does not know the repo yet in a dry run
  if dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null | grep -q "install ok installed"; then continue; fi
  if apt-cache show "$pkg" >/dev/null 2>&1; then ros_missing+=("$pkg")
  else warn "not in apt, skipped: $pkg (the ROS repository or the distro does not have it)"; fi
done
if [ "$DRY" = 1 ]; then info "would install (those apt has at run time): ${ros_missing[*]}"
elif [ ${#ros_missing[@]} -eq 0 ]; then info "all available ROS packages are already installed"; fi
if [ ${#ros_missing[@]} -gt 0 ]; then
  need_sudo "apt-get install ${#ros_missing[@]} ROS packages (large: several GB)"
  if ! act $SUDO apt-get install -y "${ros_missing[@]}"; then            # one package that cannot be installed (RealSense on a Jetson) must not keep the others out
    warn "not all at once, now one by one"
    for pkg in "${ros_missing[@]}"; do $SUDO apt-get install -y "$pkg" || warn "NOT installed: $pkg"; done
  fi
fi

# ------------------------------------------------------------------ 4. groups (serial ports and RealSense)
say "4. groups"
USER_NAME="${SUDO_USER:-${USER:-$(id -un)}}"
for g in dialout plugdev; do
  if [ "$g" = plugdev ] && ! grep -q '^plugdev:' /etc/group 2>/dev/null; then
    need_sudo "create group plugdev"
    act $SUDO groupadd plugdev
  fi
  if id -nG "$USER_NAME" 2>/dev/null | tr ' ' '\n' | grep -qx "$g"; then
    info "$USER_NAME is already in $g"
  else
    need_sudo "add $USER_NAME to $g (log out and in afterwards)"
    act $SUDO usermod -aG "$g" "$USER_NAME"
  fi
done

# ------------------------------------------------------------------ 5. udev rules (ESP32 USB-serial bridges, RealSense)
say "5. udev rules: $UDEV_RULES"
RULES_TEXT='# Caterpillar rover (written by scripts/install_ubuntu.sh). USB-serial bridges of the ESP32 boards -> group dialout.
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0660", GROUP="dialout"   # CP210x
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0660", GROUP="dialout"   # CH340
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", MODE="0660", GROUP="dialout"   # FTDI
# Intel RealSense (vendor 8086) -> group plugdev (libusb access for the camera).
SUBSYSTEM=="usb", ATTRS{idVendor}=="8086", MODE="0660", GROUP="plugdev"
'
if [ -f "$UDEV_RULES" ] && [ "$(cat "$UDEV_RULES")" = "$RULES_TEXT" ]; then
  info "already current: $UDEV_RULES"
else
  need_sudo "write $UDEV_RULES and reload udev"
  if [ "$DRY" = 1 ]; then
    printf '  [dry-run] write the udev rules (ESP32 CP210x 10c4:ea60, CH340 1a86:7523, FTDI 0403:6001 -> dialout; RealSense 8086 -> plugdev) to %s\n' "$UDEV_RULES"
    printf '  [dry-run] %s udevadm control --reload-rules && %s udevadm trigger\n' "$SUDO" "$SUDO"
  else
    TMP_RULES="$(mktemp)" || die "mktemp failed"
    printf '%s' "$RULES_TEXT" > "$TMP_RULES"
    $SUDO install -m 0644 "$TMP_RULES" "$UDEV_RULES" || { rm -f "$TMP_RULES"; die "could not write $UDEV_RULES"; }
    rm -f "$TMP_RULES"
    $SUDO udevadm control --reload-rules && $SUDO udevadm trigger || warn "udev reload failed: unplug and replug the boards"
  fi
fi

# ------------------------------------------------------------------ 6. Python venv and packages
say "6. Python venv: $VENV"
if [ "$IS_JETSON" = 1 ]; then
  REQ="$STACK_DIR/requirements-jetson.txt"
  VENV_ARGS=(--system-site-packages)
  info "Jetson: requirements-jetson.txt (torch / ultralytics come from NVIDIA's wheels, see JETSON.md)"
else
  REQ="$STACK_DIR/requirements.txt"
  VENV_ARGS=()
  info "requirements.txt"
fi
if [ -x "$VENV/bin/python" ]; then
  info "venv exists"
else
  act python3 -m venv "${VENV_ARGS[@]}" "$VENV"
fi
act "$VENV/bin/python" -m pip install -r "$REQ"

# ------------------------------------------------------------------ 7. the rover's settings file (motor directions, camera, zones)
say "7. settings file: config/user_overrides.yaml"
if [ -f "$STACK_DIR/config/user_overrides.yaml" ]; then
  info "exists, kept. Compare: diff config/user_overrides.field.yaml config/user_overrides.yaml"
else
  act cp "$STACK_DIR/config/user_overrides.field.yaml" "$STACK_DIR/config/user_overrides.yaml"
  info "made from user_overrides.field.yaml. Do the DIRECTION CHECK (FIELD_TEST.md section 1, wheels raised) before any drive"
fi

# ------------------------------------------------------------------ done
say "done"
info "Not done here (run these next, from the stack folder):"
info "  bash scripts/rover.sh build          # the ROS 2 workspace"
info "  bash scripts/rover.sh check          # what is still missing"
info "  bash scripts/rover.sh fix-opencv     # no sudo: OpenCV 4.10 for this stack (Ubuntu's 4.6 crashes it)"
info "  bash scripts/rover.sh fix-realsense  # no sudo, no build: the camera package (laptop and Jetson)"
if [ "$IS_JETSON" = 1 ]; then info "  JETSON.md                            # torch / torchvision / ultralytics wheels from NVIDIA"; fi
info "Log out and back in so the dialout and plugdev groups take effect."
if [ "$DRY" = 1 ]; then info "(dry run: nothing was changed)"; fi
exit 0
