#!/usr/bin/env bash
# Install ROS 2 Humble (desktop: RViz2, rclpy, tf2, message packages) on Ubuntu 22.04 inside WSL, plus what the Caterpillar ros_bridge needs.
# Idempotent: safe to run again, every step checks first. Needs sudo (asks for the password once).
#
#   bash scripts/setup_ros_wsl.sh            # from caterpillar_autonomy/ (or any folder)
#   ROS_DOMAIN_ID=42 bash scripts/setup_ros_wsl.sh
#
# Tunable through environment variables (nothing is hardcoded below the defaults):
#   ROS_DISTRO       humble                           (Humble = Ubuntu 22.04)
#   ROS_DOMAIN_ID    42                               written to ~/.bashrc
#   ROS_APT_KEY_URL  https://raw.githubusercontent.com/ros/rosdistro/master/ros.key
#   ROS_APT_REPO_URL http://packages.ros.org/ros2/ubuntu
set -euo pipefail

ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
ROS_APT_KEY_URL="${ROS_APT_KEY_URL:-https://raw.githubusercontent.com/ros/rosdistro/master/ros.key}"
ROS_APT_REPO_URL="${ROS_APT_REPO_URL:-http://packages.ros.org/ros2/ubuntu}"
KEYRING=/usr/share/keyrings/ros-archive-keyring.gpg
SOURCES=/etc/apt/sources.list.d/ros2.list
BASHRC="${HOME}/.bashrc"

say() { printf '\n== %s\n' "$*"; }

# ---- 0. is this the right machine?
. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
    echo "This script is for Ubuntu 22.04 (jammy) / ROS 2 Humble; found '${PRETTY_NAME:-unknown}'. Stop." >&2
    exit 1
fi
if ! grep -qi microsoft /proc/version 2>/dev/null; then
    echo "note: this does not look like WSL; continuing anyway (plain Ubuntu 22.04 works too)."
fi
if [ "$(id -u)" -eq 0 ]; then SUDO=""; else SUDO="sudo"; fi

# ---- 1. locale (ROS needs UTF-8)
say "locale"
$SUDO apt-get update
$SUDO apt-get install -y locales
$SUDO locale-gen en_US en_US.UTF-8
$SUDO update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# ---- 2. repository key and source
say "ROS 2 apt repository"
$SUDO apt-get install -y software-properties-common curl gnupg lsb-release
$SUDO add-apt-repository -y universe
if [ ! -s "$KEYRING" ]; then
    $SUDO curl -sSL "$ROS_APT_KEY_URL" -o "$KEYRING"
fi
ARCH="$(dpkg --print-architecture)"
LINE="deb [arch=${ARCH} signed-by=${KEYRING}] ${ROS_APT_REPO_URL} ${VERSION_CODENAME} main"
if [ ! -f "$SOURCES" ] || [ "$(cat "$SOURCES")" != "$LINE" ]; then
    echo "$LINE" | $SUDO tee "$SOURCES" >/dev/null
fi
$SUDO apt-get update

# ---- 3. packages
say "ros-${ROS_DISTRO}-desktop and tools"
$SUDO apt-get install -y "ros-${ROS_DISTRO}-desktop" "ros-${ROS_DISTRO}-tf2-ros" "ros-${ROS_DISTRO}-compressed-image-transport" \
    ros-dev-tools python3-pip python3-numpy python3-yaml python3-opencv python3-serial

# ---- 4. rosdep (init fails when it already exists: that is fine)
say "rosdep"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    $SUDO rosdep init
fi
rosdep update || echo "rosdep update failed (network?); run it again later"

# ---- 5. ~/.bashrc lines (added once, marked)
say "~/.bashrc"
MARK="# >>> caterpillar ros2 >>>"
if ! grep -qF "$MARK" "$BASHRC" 2>/dev/null; then
    {
        echo "$MARK"
        echo "source /opt/ros/${ROS_DISTRO}/setup.bash"
        echo "export ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
        echo "# <<< caterpillar ros2 <<<"
    } >> "$BASHRC"
    echo "added the ROS lines to $BASHRC"
else
    echo "already in $BASHRC"
fi

# ---- 6. check
say "check"
# shellcheck disable=SC1090
. "/opt/ros/${ROS_DISTRO}/setup.bash"
ros2 --help >/dev/null && echo "ros2 works"
python3 -c "import rclpy; print('rclpy', rclpy.__file__)"
echo
echo "Done. Next (from caterpillar_autonomy/, rover or simulator streaming telemetry, see ROS_SETUP.md):"
echo "  python3 -m ros_bridge.node --ros-args -p host:=<windows host> -p port:=8770"
echo "  rviz2 -d ros_bridge/rviz/caterpillar.rviz"
