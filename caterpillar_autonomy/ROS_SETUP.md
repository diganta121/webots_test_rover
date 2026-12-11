# ROS 2 on this laptop (v9, part 1)

> **Note (2026-12-11): superseded for the node-based stack by [`ROS_HOWTO.md`](ROS_HOWTO.md).** The node-based stack (`ros2_ws/`, `scripts/rover.ps1`) is the way to run ROS now. `ros/gui.py`, `ros/messages.py`, `ros/guard.py` and `ros/bridge.py` are still used. `ros/wrapper_node.py` and `scripts/ros_wsl.sh` are the older single-node route.

Result of PLAN_v9 part 1, 2026-12-07. **ROS 2 Humble runs natively on Windows 11 here, with no administrator rights, no WSL and no reboot**, through
RoboStack and pixi. The WSL2 route is prepared (below) but cannot start until the owner enables virtualization.

| What | Where | Size |
|---|---|---|
| pixi 0.86.0 (one exe, the package manager) | `C:\Users\dutta\tools\pixi\pixi.exe` | 86 MB |
| ROS 2 Humble environment (RoboStack `robostack-humble` + `conda-forge`, `win-64`) | `C:\Users\dutta\projects\ros2_win\` (`pixi.toml`, `pixi.lock`, `.pixi\envs\default`) | 3.5 GB |
| pixi download cache (shared, safe to delete) | `%LOCALAPPDATA%\rattler\cache` | 4.6 GB |

Nothing is installed system-wide: no registry change, no PATH change, no Windows feature. `scripts\ros2.ps1` puts the environment on the PATH of the
current PowerShell window only.

Installed (exact): `ros-humble-desktop 0.10.0` (rviz2 11.2.30, rclpy 3.3.22, tf2-ros 0.25.24, demo nodes, ...), `ros-humble-compressed-image-transport 2.5.5`
(RViz needs it for our JPEG camera topic), Python **3.14.10** (what RoboStack's current Humble build is made for; the repo itself must stay Python 3.10
compatible and is), numpy 2.5.5, py-opencv 5.0.0, pyyaml 6.0.3, pyserial 3.5. The Python of the simulator can be a different one: the bridge only talks to
it over TCP port 8770.

## Use it (copy and paste, Windows PowerShell)

Three windows, from `caterpillar_autonomy\` of your checkout (replace the path):

```powershell
# window 1: the simulator (or main_real.py on the rover, wheels raised first, see CLAUDE.md) streaming telemetry on 127.0.0.1:8770
py -3.13 main_sim.py --telemetry --no-dashboard --depth

# window 2: the ROS 2 environment, then the bridge
. .\scripts\ros2.ps1
python -m ros_bridge.node                      # options: --ros-args -p host:=127.0.0.1 -p port:=8770

# window 3: RViz (the 3D view is a top-down map of the arena)
. .\scripts\ros2.ps1
rviz2 -d ros_bridge\rviz\caterpillar.rviz
```

Or the bridge and RViz in one go: `ros2 launch ros_bridge/launch/bridge.launch.py rviz:=true [host:=...] [port:=...]`.

Inspect from any window with the environment active:

```powershell
ros2 topic list --no-daemon                    # ALWAYS --no-daemon, see "Known problems"
ros2 topic hz /caterpillar/odom
ros2 topic echo --once /caterpillar/odom
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /caterpillar/map
ros2 service call /caterpillar/estop std_srvs/srv/Trigger     # latches the rover's e-stop
```

`scripts\ros2.ps1` options: `-PixiDir`, `-RosEnvDir`, `-DomainId` (default 42, or the `ROS_DOMAIN_ID` already in the environment), or the variables
`CATERPILLAR_PIXI_DIR` / `CATERPILLAR_ROS_ENV_DIR`. If the rover has a token, set `$env:CATERPILLAR_TOKEN` in the bridge window (ROS_BRIDGE.md, SECURITY).

## Measured (kinematic simulator, `--depth`, bridge + RViz on this laptop, 2026-12-07)

| Topic | Rate (ros2 topic hz, 20-sample window) |
|---|---|
| `/caterpillar/odom`, `/tf`, `/caterpillar/imu` | 19.8 Hz (the sim ticks at 20 Hz) |
| `/caterpillar/scan` | 4.3 Hz |
| `/caterpillar/map` | 2.0 Hz |
| `/caterpillar/camera/image/compressed` | 8.4 Hz |
| `/caterpillar/depth/image` | 4.9 Hz |

Screenshot of RViz fed by the simulator: `docs/img/rviz_bridge.png` (occupancy grid with the rocks and craters, LiDAR returns in orange, the rover's
pose trail as arrows, TF frames).

## How it was installed (to repeat on another machine)

```powershell
# pixi: download pixi-x86_64-pc-windows-msvc.zip from https://github.com/prefix-dev/pixi/releases and unzip pixi.exe into C:\Users\<you>\tools\pixi
$env:Path = "C:\Users\<you>\tools\pixi;$env:Path"
mkdir C:\Users\<you>\projects\ros2_win ; cd C:\Users\<you>\projects\ros2_win
pixi init . -c robostack-humble -c conda-forge --platform win-64
pixi add ros-humble-desktop ros-humble-compressed-image-transport pyserial pyyaml numpy py-opencv   # 15 to 25 minutes, ~3.5 GB
```

## Known problems (all handled by the scripts / docs, listed so they are not rediscovered)

* **`ros2 topic list` hangs forever** with the ROS 2 daemon on Windows. Always pass `--no-daemon` (`ros2 topic list --no-daemon`, `ros2 node list --no-daemon`).
  `ros2 topic hz`, `echo`, `service call` do not use the daemon and are fine. `ros2 pkg list` takes minutes (Defender scanning thousands of files).
* **`rviz2.exe` exits at once with 0xC0000135** (a DLL is missing): RoboStack's PowerShell activation script calls `Library\local_setup.ps1`, which does not
  exist in the Windows packages, so `Library\opt\rviz_ogre_vendor\bin` (OgreMain.dll) never reaches the PATH. `scripts\ros2.ps1` runs `Library\local_setup.bat`
  in `cmd` and copies the variables it sets. (Found with a small PE-import walker; there is no `dumpbin` here.)
* **Windows Firewall asks "allow Python on public and private networks"** the first time a ROS 2 process opens its DDS sockets. Everything on this
  laptop works over loopback without it, so cancelling is fine; allow it (private networks only, needs your admin password) only if ROS nodes on another
  machine or in WSL must talk to this one.
* The RViz 3D view is only a plain top-down map: RViz here has no robot model (no URDF yet).
* `ros2 doctor` warnings ("rcl has been updated to a new version") are only the package index being newer than the pinned build.
* The simulator prints `Error, more than one new minima found.` now and then: not from this work (a library message in the sim), harmless.

## Remove everything

Nothing else was touched. Delete these (no uninstaller needed, no admin):

```powershell
Remove-Item -Recurse -Force C:\Users\dutta\projects\ros2_win      # the ROS environment, 3.5 GB
Remove-Item -Recurse -Force C:\Users\dutta\tools\pixi             # pixi itself
Remove-Item -Recurse -Force $env:LOCALAPPDATA\rattler\cache       # download cache, 4.6 GB (optional, pixi recreates it)
Remove-Item -Recurse -Force $env:USERPROFILE\.ros\log             # ROS logs (optional)
```

## WSL2 (what the owner asked for): steps only the owner can do

WSL2 cannot start on this laptop: `wsl -d Ubuntu --exec ...` gives `HCS_E_HYPERV_NOT_INSTALLED`, because the Virtual Machine Platform feature is off and
CPU virtualization is off in the firmware. That needs an administrator, the BIOS and a reboot, so it was **not** done by the agent. Steps:

1. **BIOS / UEFI**: reboot, open the firmware setup (usually F2, Del or F10 at power on), switch on **Intel Virtualization Technology** (AMD: SVM Mode),
   save and boot Windows. Check: Task Manager > Performance > CPU shows "Virtualization: Enabled".
2. **Administrator PowerShell** (right click > Run as administrator): `wsl --install --no-distribution`, then **reboot** when asked.
3. After the reboot (normal PowerShell): `wsl --update` and `wsl --install -d Ubuntu-22.04` (a user name and password are asked once).
   The existing distro named "Ubuntu" can stay as it is; ROS 2 Humble needs Ubuntu **22.04** (Humble is built for jammy), so use the new one.
4. Inside Ubuntu 22.04: `cd /mnt/c/Users/dutta/projects/<your checkout>/caterpillar_autonomy` then `bash scripts/setup_ros_wsl.sh`
   (adds the ROS repository, installs `ros-humble-desktop`, `ros-dev-tools`, runs rosdep, adds two lines to `~/.bashrc`; safe to run twice; 5 to 10 GB).
5. Run the bridge in WSL against the simulator on Windows: `python3 -m ros_bridge.node --ros-args -p host:=<windows host> -p port:=8770` with
   `<windows host>` = `ip route show default | awk '{print $3}'` (NAT mode) or `127.0.0.1` if you set `networkingMode=mirrored` in `%UserProfile%\.wslconfig`,
   and start the Windows side with `--telemetry-host 0.0.0.0` (set `CATERPILLAR_TOKEN` first, ROS_BRIDGE.md SECURITY). RViz in WSL2 opens through WSLg.

`scripts/setup_ros_wsl.sh` was only syntax-checked (`bash -n`); it was **not run** (no working WSL here) and shellcheck was not available, so expect to
read its output on the first real run.
