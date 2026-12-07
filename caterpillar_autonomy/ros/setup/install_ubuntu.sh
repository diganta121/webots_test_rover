#!/usr/bin/env bash
# Set up ROS 2 and the Caterpillar ROS wrapper / GUI on Ubuntu (default: Ubuntu 24.04 + ROS 2 Jazzy).
#
#   bash ros/setup/install_ubuntu.sh --dry-run               # read what it would do; changes nothing
#   bash ros/setup/install_ubuntu.sh --role laptop           # the operator laptop: ROS desktop + GUI dependencies
#   bash ros/setup/install_ubuntu.sh --role jetson           # the rover computer: ROS base + stack dependencies + serial access
#   bash ros/setup/install_ubuntu.sh --role both             # one machine for development (wrapper in simulation + GUI)
#
# Written 2026-12-07 on Windows from the ROS 2 install docs and ROS_LAB setup/install.sh. NOT YET RUN on a real Ubuntu: if a step
# fails, the manual steps are in ros/README.md, and the failing line tells you which. Re-runnable (skips what is already done).
#
# Options: --distro jazzy|humble (default jazzy)  --role laptop|jetson|both (default laptop)  --domain-id N (default: ros.domain_id from
#          config/robot.yaml)  --with-gazebo (ros-<distro>-ros-gz: Gazebo Harmonic on Jazzy, for gazebo/)  --no-bashrc  -y  --dry-run  --help
set -euo pipefail

DISTRO="jazzy"
ROLE="laptop"
DOMAIN_ID=""
EDIT_BASHRC=1
WITH_GAZEBO=0
ASSUME_YES=0
DRY=0

usage() { sed -n "2,16p" "$0" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
  case "$1" in
    --distro) DISTRO="${2:?--distro needs a value}"; shift 2 ;;
    --role) ROLE="${2:?--role needs a value}"; shift 2 ;;
    --domain-id) DOMAIN_ID="${2:?--domain-id needs a value}"; shift 2 ;;
    --no-bashrc) EDIT_BASHRC=0; shift ;;
    --with-gazebo) WITH_GAZEBO=1; shift ;;
    -y|--yes) ASSUME_YES=1; shift ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

case "$DISTRO" in
  jazzy) WANT_UBUNTU="24.04"; WANT_CODENAME="noble" ;;
  humble) WANT_UBUNTU="22.04"; WANT_CODENAME="jammy" ;;
  *) echo "unsupported --distro $DISTRO (jazzy or humble)" >&2; exit 2 ;;
esac
case "$ROLE" in laptop|jetson|both) ;; *) echo "unsupported --role $ROLE" >&2; exit 2 ;; esac

STACK_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"     # caterpillar_autonomy/
SUDO=""
if [ "$(id -u)" -ne 0 ]; then SUDO="sudo"; fi

say() { printf '\n== %s\n' "$*"; }
# run CMD...: print it; execute unless --dry-run
run() {
  printf '   $ %s\n' "$*"
  if [ "$DRY" -eq 0 ]; then "$@"; fi
}
# run_sh "string": same, for pipelines
run_sh() {
  printf '   $ %s\n' "$1"
  if [ "$DRY" -eq 0 ]; then bash -c "$1"; fi
}

# ------------------------------------------------------------------ 0. what will happen
say "Plan: ROS 2 $DISTRO, role $ROLE, stack at $STACK_DIR"
if [ "$DRY" -eq 1 ]; then echo "   (dry run: nothing below is executed)"; fi

if [ ! -f /etc/os-release ]; then
  echo "no /etc/os-release: this script is for Ubuntu" >&2
  if [ "$DRY" -eq 0 ]; then exit 1; fi
else
  # shellcheck disable=SC1091
  . /etc/os-release
fi
CODENAME="${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}"
if [ "${ID:-}" != "ubuntu" ] || [ "${VERSION_ID:-}" != "$WANT_UBUNTU" ]; then
  echo "ROS 2 $DISTRO needs Ubuntu $WANT_UBUNTU (this is ${PRETTY_NAME:-unknown})." >&2
  echo "Other options: a $WANT_UBUNTU VM / dual boot, or Docker: docker run -it ros:$DISTRO" >&2
  if [ "$DRY" -eq 0 ]; then exit 1; fi
fi
ARCH="$(uname -m)"
if [ "$ROLE" = "jetson" ] && [ "$DISTRO" = "jazzy" ] && [ "$ARCH" = "aarch64" ] && [ -f /etc/nv_tegra_release ]; then
  echo "NOTE: this is a Jetson. JetPack 6 is Ubuntu 22.04; Jazzy needs 24.04. If the OS check above passed you are on a newer JetPack." >&2
fi

if [ -z "$DOMAIN_ID" ]; then
  DOMAIN_ID="$(python3 - "$STACK_DIR" <<'PY' 2>/dev/null || true
import sys, yaml
with open(sys.argv[1] + "/config/robot.yaml", encoding="utf-8") as f:
    print(int(yaml.safe_load(f)["ros"]["domain_id"]))
PY
)"
  DOMAIN_ID="${DOMAIN_ID:-42}"      # python3-yaml is not installed yet on a bare machine: fall back to the value shipped in robot.yaml
fi
echo "   ROS_DOMAIN_ID will be $DOMAIN_ID (must be the same on the laptop and the Jetson; the router rules may fix it)"

if [ "$ASSUME_YES" -eq 0 ] && [ "$DRY" -eq 0 ]; then
  read -r -p "Continue? [y/N] " ans
  case "$ans" in y|Y|yes|YES) ;; *) echo "aborted"; exit 1 ;; esac
fi

# ------------------------------------------------------------------ 1. base packages
say "1/6 base packages"
run $SUDO apt-get update
run $SUDO apt-get install -y curl gnupg lsb-release ca-certificates software-properties-common locales build-essential git \
    python3-venv python3-pip python3-yaml python3-numpy python3-opencv python3-serial openssh-client rsync
if [ "$ROLE" != "jetson" ]; then
  run $SUDO apt-get install -y python3-tk python3-pil python3-pil.imagetk    # the GUI: Tkinter + Pillow (JPEG in Tk)
fi
run $SUDO locale-gen en_US en_US.UTF-8
run $SUDO update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# ------------------------------------------------------------------ 2. ROS 2 apt source
say "2/6 ROS 2 apt source"
run $SUDO add-apt-repository -y universe
if [ -f "/etc/apt/sources.list.d/ros2.sources" ] || [ -f "/etc/apt/sources.list.d/ros2.list" ]; then
  echo "   ROS 2 apt source already present, skipping"
else
  # The official method since 2024: the ros2-apt-source package (installs the key and the source file).
  # If GitHub is unreachable, follow https://docs.ros.org/en/$DISTRO/Installation/Ubuntu-Install-Debs.html by hand.
  run_sh 'ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" "{print \$4}") && test -n "$ROS_APT_SOURCE_VERSION" && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.'"$CODENAME"'_all.deb"'
  run $SUDO dpkg -i /tmp/ros2-apt-source.deb
fi
run $SUDO apt-get update

# ------------------------------------------------------------------ 3. ROS 2 packages
say "3/6 ROS 2 $DISTRO packages"
if [ "$ROLE" = "jetson" ]; then ROS_META="ros-$DISTRO-ros-base"; else ROS_META="ros-$DISTRO-desktop"; fi
run $SUDO apt-get install -y "$ROS_META" python3-colcon-common-extensions python3-rosdep python3-argcomplete
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then run $SUDO rosdep init; fi
run rosdep update
if [ "$WITH_GAZEBO" -eq 1 ]; then
  # Jazzy pairs with Gazebo Harmonic (gz-sim 8); the CAC 2027 arena in gazebo/ is written for it. Humble's ros-gz is Gazebo Fortress: not supported.
  if [ "$DISTRO" != "jazzy" ]; then echo "NOTE: gazebo/ targets Gazebo Harmonic; $DISTRO's ros-gz uses an older Gazebo" >&2; fi
  run $SUDO apt-get install -y "ros-$DISTRO-ros-gz"
fi

# ------------------------------------------------------------------ 4. python environment (the stack on the rover side)
say "4/6 python environment"
if [ "$ROLE" = "laptop" ]; then
  echo "   laptop: the GUI needs only system packages (rclpy, Tk, Pillow, PyYAML); no venv"
else
  VENV="$STACK_DIR/.venv-ros"
  if [ ! -d "$VENV" ]; then run python3 -m venv --system-site-packages "$VENV"; fi
  REQ="$STACK_DIR/requirements.txt"
  if [ "$ROLE" = "jetson" ] && [ -f "$STACK_DIR/requirements-jetson.txt" ]; then REQ="$STACK_DIR/requirements-jetson.txt"; fi
  run "$VENV/bin/pip" install -r "$REQ"
fi

# ------------------------------------------------------------------ 5. serial access (rover side)
say "5/6 serial port access"
if [ "$ROLE" != "laptop" ]; then
  run $SUDO usermod -aG dialout "${USER:-$(id -un)}"
  echo "   log out and in again for the dialout group to apply (ESP32 boards on /dev/ttyUSB* /dev/ttyACM*)"
else
  echo "   laptop: not needed"
fi

# ------------------------------------------------------------------ 6. shell setup
say "6/6 shell setup"
BASHRC="$HOME/.bashrc"
MARK_BEGIN="# >>> caterpillar ros >>>"
MARK_END="# <<< caterpillar ros <<<"
BLOCK="$MARK_BEGIN
source /opt/ros/$DISTRO/setup.bash
export ROS_DOMAIN_ID=$DOMAIN_ID
$MARK_END"
if [ "$EDIT_BASHRC" -eq 0 ]; then
  echo "   --no-bashrc: add these lines yourself:"; echo "$BLOCK" | sed 's/^/     /'
elif grep -qF "$MARK_BEGIN" "$BASHRC" 2>/dev/null; then
  echo "   $BASHRC already has the caterpillar block, leaving it"
elif [ "$DRY" -eq 1 ]; then
  echo "   would append to $BASHRC:"; echo "$BLOCK" | sed 's/^/     /'
else
  printf '\n%s\n' "$BLOCK" >> "$BASHRC"
  echo "   appended the ROS source line and ROS_DOMAIN_ID=$DOMAIN_ID to $BASHRC"
fi

# ------------------------------------------------------------------ verify
say "Verify (open a NEW terminal first so ~/.bashrc loads)"
cat <<EOF
   cd $STACK_DIR
   python3 -m unittest tests.test_ros_messages tests.test_ros_guard tests.test_ros_gui_model tests.test_ros_preflight   # pure logic
   python3 -m ros.preflight --role $([ "$ROLE" = jetson ] && echo jetson || echo laptop) --no-live                      # static checks
   # the arena in Gazebo (needs --with-gazebo):  gz sdf --check gazebo/worlds/cac2027_arena.sdf && gz sim -r gazebo/worlds/cac2027_arena.sdf
   # simulation end to end on one machine (two terminals):
   #   $( [ "$ROLE" = laptop ] && echo "python3" || echo ".venv-ros/bin/python" ) -m ros.wrapper_node --source sim
   #   python3 -m ros.gui
EOF
if [ "$DRY" -eq 1 ]; then say "dry run finished: nothing was changed"; else say "done"; fi
