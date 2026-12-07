# Plan: ROS 2 wrapper GUI (laptop in hand, Jetson on the bot)

Written 2026-12-04. Status (2026-12-07): **phases 1 and 2 are written, not yet run on Ubuntu.** Code is in `caterpillar_autonomy/ros/` (read its `README.md`); the pure logic is unit-tested on Windows, the ROS node, GUI and install script need the owner's Ubuntu 24.04 machine. **Route A chosen 2026-12-04. Distro changed on 2026-12-07 from Ubuntu 22.04 + Humble to Ubuntu 24.04 + ROS 2 Jazzy** (owner's instruction; sections 3 and 6). Other questions are still open (section 6), above all the Jetson OS. Read [`CAC2027_BUILD_ANALYSIS.md`](CAC2027_BUILD_ANALYSIS.md) first; the rules that shape this plan are summarised there.

## 1. What the owner asked for

1. Keep working on `caterpillar_autonomy/`, but turn its GUI into a **ROS wrapper based GUI**.
2. Today the GUI is the stack's web dashboard and runs on the same laptop that runs the core (`127.0.0.1:8765`, no authentication). The wanted setup is: **the GUI runs on the operator's laptop, in hand, and talks to a Jetson mounted on the bot.**
3. One of two routes: **(A)** update the Caterpillar code, or **(B)** write a new stack from scratch. Not decided yet.
4. `KL-Mithunvel/ROS_LAB` holds the owner's earlier ROS 2 work and is the **reference** for this. It is added to this repo as a git submodule.

## 2. The reference: `reference/ROS_LAB` (git submodule)

- Source: <https://github.com/KL-Mithunvel/ROS_LAB> (public, the owner's). Pinned commit is recorded in the parent repo; at the time of adding it was `758d030`.
- **Read-only reference.** Do not edit files in it from this repo. To refresh the pin: `git -C reference/ROS_LAB pull` then commit the new pointer in this repo.
- **Checkout:** `git submodule update --init reference/ROS_LAB`. Do **not** use `--recursive`: ROS_LAB has its own submodules (`bots/BeetleBot`, `jetbot`, `acrux`, `wolf`, `rhino`) that are large and not needed here.

What in it matters for this work (all paths under `reference/ROS_LAB/`):

| File | What it shows | Use for us |
|---|---|---|
| `waypoint_mission/tools/acrux_gui.py` (about 1,570 lines, Tkinter + `rclpy`) | One laptop window for a remote robot: latching **E-STOP** (streams zero velocity, cancels goals, and also sends a zero over SSH as a second path), live camera/LiDAR/map, drive pad, mission start/stop and commands, mode switch, driver helpers. Robot sudo password kept in memory only. | The shape of the operator GUI. Matches the owner's stated Python GUI preference (Tkinter). |
| `waypoint_mission/mission.py` | A **pure-Python state machine with no ROS**, commands and results in, actions out; unit-tested without ROS. | The same pattern we want: keep the core ROS-free and wrap it. |
| `waypoint_mission/mission_node.py` | The thin ROS 2 adapter around that state machine; live commands as `std_msgs/String` on `/waypoint/command`. | Template for the wrapper node. |
| `waypoint_mission/tools/image_throttle.py` | Throttles camera topics for a remote viewer. | Needed for the 4,000 Kbps link cap. |
| `waypoint_mission/tools/README.md`, `acrux`, `acrux.env`, `setup-key.sh`, `vnc.sh`, `dev-mode.sh` | SSH key setup, remote commands, VNC, demo/development mode on a remote robot. | Jetson access and bring-up runbook. |
| `waypoint_mission/lab_preflight.py` | Read-only preflight checks (distro, TF, `cmd_vel` chain, sensors). | Model for a pre-run check on the Jetson. |
| `learn/build/03-build-a-ros2-autonomy-stack.md` to `08-navigation-and-path-planning.md` | The owner's own notes on building a ROS 2 stack from scratch: description/TF, simulation, `ros2_control`, SLAM, Nav2. | The spine for route B. |
| `setup/INSTALL.md` | Installing ROS 2 and tools on a bare machine. | Laptop and Jetson setup. |

Caveats from ROS_LAB itself: `mission_node.py` and the safety launch were written but **never run on a robot**; `acrux_gui.py` needs ROS 2 **Humble** sourced and re-launches itself on the system Python, so it is a Linux-style setup (the owner's dev laptop here is Windows 11, see open question 1).

## 3. Decision: route A (made 2026-12-04)

**Decided: route A.** The owner saw no advantage in B. Checked honestly: B's real advantages are the ROS ecosystem (Nav2, `ros2_control`, rosbag), having no inherited code, and learning value. For the event none of these outweighs losing the existing core, 320 tests and the safety supervisor, and the stack already has its own record/replay. B stays available as a later learning track that reuses the same GUI and message set. **Known risk of A:** the inherited code is mostly simulator-verified and the friend's `rules-2026` and `calib-lab` branches are missing, so the first step of A is getting those branches in (Phase 0), not writing ROS code.

The comparison that was used (kept for the record):

| | **A. Update `caterpillar_autonomy/`** | **B. New ROS 2 stack from scratch** |
|---|---|---|
| Idea | Keep the existing core. Add a headless ROS 2 wrapper node on the Jetson that publishes status and accepts commands; the laptop GUI becomes a ROS 2 client. | Build description, control, localization, SLAM, navigation and mission as ROS 2 packages (Nav2 etc.) following ROS_LAB `learn/build/`. |
| What exists | About 27,000 lines, 320 tests, a safety supervisor, pose filters, SLAM, vision, mission cycle, firmware protocols, record/replay. Core is already ROS-free behind an adapter interface. | Nothing for this rover. ROS_LAB has study notes and one robot mission, not a Caterpillar stack. |
| Risk | The stack is big and written by someone else; much of it is only simulator-verified. Merged `main` lacks the friend's two best branches. Python 3.10 floor matches a Jetson. | Large effort against a fixed event date; no safety layer, no crater/rock logic, no mechanism yet. Nav2 is built for walls-and-map robots, and walls cannot be used as a sensor here. |
| Learning value | Moderate. | High, and it is the stated long-term aim of ROS_LAB. |
| Fits the "wrapper" wording | Yes, literally: ROS wraps the existing core. | The wrapper idea disappears; ROS **is** the stack. |

**Outcome:** A for the event, because it gets the GUI-on-laptop split working soonest and reuses the safety design. B is a separate, later track that would reuse the same laptop GUI and message definitions.

## 4. Target architecture (route A, proposed)

```
 Operator laptop (in hand)                Wi-Fi (competition router)             Jetson on the bot
 ------------------------                 --------------------------             -----------------
 GUI (Tkinter, rclpy client)  <--ROS 2 topics/services--------------------------> caterpillar_ros wrapper node
   - telemetry, map, camera (throttled)                                              wraps App / AutonomyCore
   - Start / Stop / Hold, mission commands                                           (existing adapters/hardware.py)
   - E-STOP (software, extra)                                                          |  USB serial
   - hands-free lock                                                                   +-> motor ESP32, sensor ESP32, mechanism ESP32
                                                                                       +-> RealSense (USB)
                                                                                     physical E-STOP cuts the batteries (hardware)
```

Rules of the design:

1. **The core stays ROS-free.** The wrapper only calls `App` / `AutonomyCore` and maps `SensorFrame`, status, and commands to ROS messages. The pure message-mapping logic is testable without ROS, as `mission.py` is in ROS_LAB.
2. **Invariants of `caterpillar_autonomy/CLAUDE.md` are untouched.** The safety supervisor stays the last step before the motors; any exception stops the rover; the motor firmware protocol is not changed. The ROS layer must never publish a drive command around the supervisor.
3. **Link loss holds the rover.** A silent GUI or a lost link must produce zero (the existing `link_ok` / dead-link behaviour), not a continued run. In autonomy the rover keeps its mission; GUI loss must not be able to start motion.
4. **Rule compliance built into the GUI:**
   - a **hands-free lock**: while an autonomy attempt is declared, the GUI publishes no control input (telemetry only), because touching controls zeroes the attempt;
   - no orientation or pose data can be sent to the robot during an autonomous period;
   - the GUI records the declarations (start/end of an attempt) with timestamps, for the judges;
   - the software E-STOP is **in addition to** the physical battery-disconnect button, never a substitute.
5. **Bandwidth:** average link at most 4,000 Kbps. Images go over compressed, throttled topics (see `image_throttle.py`); LiDAR and map at reduced rate; measure the real average on the router before trusting it.
6. **Security:** the current dashboard has no authentication. Do not expose it on the bot's Wi-Fi. ROS 2 DDS traffic over Wi-Fi needs a fixed `ROS_DOMAIN_ID`; assigned SSID, WPA2/3 required by the rules.
7. **Reuse the GUI work for route B.** Keep the message set small and documented so a future from-scratch stack can serve the same GUI.

## 5. Phases

Each phase lists goal, steps, files and success criteria. Dev machine first, hardware last (`CLAUDE-COMMON.md`).

### Phase 0: decisions and gates (no code)
- **Goal:** settle the open choices and record them.
- **Steps:** route A is chosen (section 3); get `rules-2026` and `calib-lab` from the friend and merge them first; confirm the Jetson model and OS (a Jetson Orin Nano with JetPack 6 is Ubuntu 22.04, which pairs with ROS 2 Humble; **verify**); decide where the GUI runs (open question 1); record the "where does it run" gate outcome in `.CLAUDE/CLAUDE-LOG.md`.
- **Files:** this document, `.CLAUDE/CLAUDE-LOG.md`, `TODO.md`.
- **Success:** the open questions below are answered in writing.

### Phase 1: ROS-free message layer and wrapper skeleton (dev machine)
- **Status 2026-12-07: written.** `ros/messages.py`, `guard.py`, `bridge.py`, `wrapper_node.py`, tests `tests/test_ros_{messages,guard,bridge,gui_model,preflight}.py` (96 tests pass on Windows without ROS). Deviation from the proposal: payloads are JSON in `std_msgs/String` (no custom message package, no `colcon build`); `preflight.py` lives at `ros/preflight.py`. Wrapper node not yet run on ROS.
- **Goal:** define exactly what crosses the wire and test it without ROS.
- **Steps:** list the topics/services (status, pose, map, obstacles, mission state and commands, mechanism, health, E-STOP); write a pure-Python mapper between the core's status dict / `DriveCommand` and plain message dataclasses; unit-test it (happy path, stale data, NaN, link loss, command during a declared autonomy attempt). Wrapper node runs the **kinematic simulator** (`main_sim.py` front end) as its source.
- **Files (proposed, new):** a new package folder next to the stack, for example `caterpillar_autonomy/ros/`, plus tests in `caterpillar_autonomy/tests/`. No change to `autonomy/` except possibly a small, tested hook if the status needs one.
- **Success:** the existing test suite still has only the known failures; new tests pass with no ROS installed; the node publishes simulator telemetry on a ROS 2 machine.

### Phase 2: laptop GUI (dev machine, simulator)
- **Status 2026-12-07: written, not run.** `ros/gui.py` (Tk + rclpy, patterned on ROS_LAB `acrux_gui.py` minus Nav2/SSH), `ros/image_throttle.py`, `ros/setup/install_ubuntu.sh`. First-run checklist: `ros/README.md` section 6.
- **Goal:** the GUI works against the simulator over a real network hop.
- **Steps:** build the GUI from the ROS_LAB pattern (telemetry panels, map, throttled camera, Start/Stop/Hold, mission commands, latching E-STOP, hands-free lock, declaration log); run wrapper and GUI on two machines or a machine plus WSL/VM.
- **Success:** a full simulated mission is driven and watched from the GUI; killing the link makes the rover hold; E-STOP latches and needs a deliberate release; no control traffic in hands-free mode.

### Phase 3: Jetson bring-up (hardware, last)
- **Goal:** the same wrapper runs on the Jetson with real boards.
- **Steps:** follow the Preflight Gates in `.CLAUDE/CLAUDE.md` (wheels lifted, power cut-off in reach, lowest speed); Connections check, then self-tests; GUI over the competition router; measure the average bandwidth.
- **Hardware parts:** serial ports, RealSense USB, DDS over Wi-Fi, Jetson power and thermals. Pure logic parts were verified in phases 1-2.
- **Success:** friend's "next steps" list (`CONTEXT.md` section 6) completed on the Jetson; average link under 4,000 Kbps.

### Phase 4: event compliance
- **Goal:** meet the rules that are not software.
- **Steps:** physical E-STOP and battery isolation, COTS energy logger wired before the kill switch, markers and arrows, wall-free sensing explanation, the gaps in section 8 of the analysis.
- **Success:** the inspection checklist in the analysis is all ticked.

## 6. Open questions for the owner

1. ~~Where does the GUI run?~~ **Answered 2026-12-04: the owner will dual boot Ubuntu on the laptop**, so the GUI runs natively on Linux with ROS 2 (no WSL2 or bridge needed). Windows 11 stays for the existing dev setup. **Decided 2026-12-07 (replaces the 2026-12-04 choice of Ubuntu 22.04 + Humble): Ubuntu 24.04 LTS + ROS 2 Jazzy.** The code is distro-neutral (`ros/setup/install_ubuntu.sh --distro humble` works too). **Consequence to resolve:** JetPack 6 on an Orin Nano is Ubuntu 22.04, which has no Jazzy packages, and laptop and Jetson must run the same distro. Options: a 24.04-based Jetson image, Docker `ros:jazzy` on the Jetson, or fall back to Humble on both (see question 3; `ros/README.md` section 4). Python on 24.04 is 3.12; the stack must stay 3.10-compatible (Jetson floor), which the new code respects. The 2026-12-04 reasoning for Humble, kept for the record: `acrux_gui.py` in the reference targets Humble, 22.04 ships Python 3.10 (the stack's hard floor), and it probably matches the Jetson (JetPack 6 is Ubuntu 22.04; verify, question 3). ROS_LAB's BeetleBot notes use Jazzy (Ubuntu 24.04); that is not used here. Revisit only if the Jetson turns out to need a different distro. Dual boot means the stack's Windows-only parts (serial `COMx` names, Windows timer boost) must not be assumed; they are guarded by OS checks per the stack's rules, but this needs a test run on Ubuntu.
2. ~~Route A or B?~~ Answered: A (section 3).
3. **Which Jetson and which JetPack?** Needed to choose the ROS 2 distro; ROS_LAB targets Humble on Ubuntu 22.04.
4. **Does the laptop also ride on the bot in any mode** (rules allow an onboard laptop on its own battery)? The plan assumes not.
5. **Is the missing friend work (`rules-2026`, `calib-lab`) arriving before this starts?** Phase 1 should be built on top of it.
