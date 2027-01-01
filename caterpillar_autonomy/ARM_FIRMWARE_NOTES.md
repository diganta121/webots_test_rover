# Arm firmware (270 deg version): findings, host-side workarounds, questions (2026-12-23)

**The arm stays off until the questions at the end are answered.** Nothing was run, flashed or changed. This is a source reading only.

## Which source was checked

- The repo sketch (`firmware/mechanism_esp32_v2/mechanism_esp32_v2.ino`) is the old 180 degree version with `LIMITS_CONFIRMED = false` (line 52).
- The findings are about the pasted 270 degree version, which has `LIMITS_CONFIRMED = true` (line 61). The copy read here is `/home/dig/.claude/paste-cache/ac5103a4d4008e7d.txt`. It is a cache file, so save a proper copy if it should be kept.
- **"FW:n" below means line n of the pasted copy.** Other paths are under `caterpillar_autonomy/`.
- What is flashed on the board now is unknown.

## Keeping the arm off today

- `user_overrides.yaml` and `user_overrides.field.yaml` have `mechanism: false`, and `robot.yaml` has `arm.enabled: false`. Keep both.
- Turning the mechanism on (or stage 6) with `arm.enabled: false` makes the mission send `ACTION ARM_DOWN` / `DUMP` (`autonomy/mission.py:688-719`). The pasted firmware would carry them out with old-arm poses.
- The sure way is to leave the board or servo supply disconnected.

## What the host protects now (2026-12-23)

Code: `autonomy/arm/guard.py` (rules), `adapters/hardware.py` `MechanismEsp32` (sends), `autonomy/mission.py` (stops the rover), settings `arm.guard` in
`config/robot.yaml`. Tested only against a simulated board (`tests/test_arm_protection.py`), **never on the real one**. Firmware unchanged, arm still off by
default. Where the findings below say "host workaround", this table says what was built. "Stop" = one HOLD, then no arm command until the operator
presses "Clear arm stop" on the Arm tab; the mission goes to FAULT and says why. RELAX is never sent.

| # | Protection | What it does |
|---|---|---|
| 1 | JOINTS numbers | Go on from the number in the ARM line. A higher number counts only when two ARM lines in a row agree (a garbled one would block the board). |
| 2 | ACTION on the 4-DOF board | ARM_DOWN, ARM_UP and DUMP are refused (`REFUSED, nothing sent: ...`). The board is known from HELLO_ACK, before its first line. The 1-DOF board still gets them. |
| 3 | ACTION numbers | Program start time x 1000 + mission number; answers from an earlier program are ignored. |
| 4 | Limits | `arm.guard.limit_*` (270 degree table) and `arm.joints.*.limit_*`, the tighter one. Outside, NaN or a wrong count: refused and stop. |
| 5 | Resting currents | At the confirmation: left, right, total and total - left - right must be within +-1000 mA (1 s mean). No data = refused too. |
| 6 | "Arm is at home" | Needed after every program start, board restart, or reconnect outside a run. Refused when the board reports other angles than home, or when `arm.joints.*.home_deg` is not the board's home. A USB reconnect **during a run** needs no operator (owner 2027-01-01): the mission sends only `arm.guard.home_deg` (`JOINTS`), waits until the board has reported it for `fold_settle_s`, then drives on without digging or dumping until the next Start. The reports are the board's commands, not measurements; a restarted board jumps to home with its first `JOINTS`. UNVERIFIED. |
| 7 | OVL, lost or old current data (0.5 s), brown-out | Stop. After OVL there is no back-off: the board drops commands while the current is high. |
| 8 | Overload seen by the host | At once 3 degrees back along the reported path, again after 0.4 s if the current is still high, at most 3 steps. Then always stop. Never after an emergency stop. |

Mission: when ARM_UP fails, a DUMP does not end, or an arm task fails with the arm not in its stow pose, the rover stops and asks instead of driving on.
On the hardware profile the arm position is unknown after a program start: the arm is raised first; if that is refused, nothing drives.

**Safe choices made, the owner may want others**
- On the real board every overload ends at the operator. The automatic "shallower and slower" retries of `excavate.py` now happen only in simulation.
- `arm.joints` still describes the old arm, because its geometry (`zero_deg`, links) is not measured. So the confirmation is refused with the shipped file and
  the arm cannot move. To use it: copy limits and home from `arm.guard`, set `servo_max_deg: 270`, and measure `zero_deg`, `sign`, links and mount.
- After a program crash with the arm away from home: support the arm, switch the board off, place it at home, switch it on.

**Not protected**
- The board reports ordered angles, not measured ones: "stowed", "home" and "back 3 degrees" are what was ordered. The operator has to look.
- After a stop the servos stay powered and may still push. If OVL comes before the host sees the overload, nothing unloads them.
- A dead sensor that reads about 0 mA passes the resting check. The board's own limit still uses uncalibrated constants (finding 5).
- A hung host, a lost USB cable, damaged JOINTS text (no checksum), the elbow pulse at power-up, a missing E-stop input (finding 8), another program on the port.
- A board restart is seen only after it happened, and only if an ARM line with LOCKED arrives; the servos are without power until then.
- ROS split (brain and base in two programs): arm feedback and the two buttons are not carried over the link, so with `arm.enabled` the mission refuses to start.
- The numbers in `arm.guard` (1000 mA, 3 degrees, 0.4 s, 3 steps) are estimates, not measurements.

## The 8 findings

### 1. Overload hold keeps pushing. Confirmed.
- The hold sets the target to the ordered angle `cur`, not a measured one (FW:119, 225-227). PWM stays on.
- While the hold is active and arm current is above 0.8 x `HARD_MA`, JOINTS is dropped (FW:170). Its sequence number is still used up (FW:167).
- The host never sends RELAX: `encode_relax` exists (`autonomy/arm/protocol.py:62`) but nothing calls it.
- Also: `autonomy/arm/excavate.py` never reads `fb.ovl`, and its "hold where the arm is" (line 279) uses the same ordered angle. `adapters/hardware.py` never clears `arm_ovl` once set.

**Host workaround (partial)**
- `excavate.py`: on overload, do not just hold. Command a few degrees back against the last direction of travel, so the servo unloads. Do it at once, before the board's 200 ms hold starts.
- `excavate.py` + `adapters/hardware.py`: if `OVL` arrives or current stays high, send RELAX, stop the arm task and ask the operator.
- **RELAX is not a clean way out.** The arm can fall. The board keeps the old `cur`, so the next JOINTS re-attaches at the blocked angle at full speed (FW:100, 236) before moving on. The hold flag is also not cleared by RELAX (FW:106-117).

**Cannot protect against:** a hung host or lost USB, a stall that draws less than the thresholds, wrong current readings (finding 5). A real fix needs firmware.

### 2. Action stays busy after overload, HOLD or RELAX. Confirmed.
- An action finishes only when `mode == MOVING` and the servo loop runs (FW:256-266). HOLD and overload set `HOLDING` (FW:185, 227); RELAX detaches (FW:186).
- A later JOINTS clears the overload hold but returns early while busy (FW:171-172). The mode stays HOLD.
- ABORT clears busy (FW:190) but not the overload hold (FW:187-191). The next ACTION is accepted and then never moves. A JOINTS clears the hold (FW:171).

**Host workaround**
- Best: do not use ACTION at all on this firmware (see 3).
- If ACTION is kept, in `adapters/hardware.py`: after HOLD, OVL, RELAX or a timeout, send ABORT, then a JOINTS with the last reported angles, then the new ACTION.

**Cannot protect against:** the JOINTS is ignored while current is still high. After a RELAX that JOINTS re-powers the arm (finding 6).

### 3. ARM_DOWN / DUMP poses are for the old arm. Confirmed.
- Yaw is 90 in both (FW:48-49). The centre is 135 (FW:35, 41), so 90 is 45 degrees to one side.
- Wrist 20 is below the new minimum 40 and is silently clamped (FW:141). Shoulder 110 and elbow 110 are also old-arm values.
- ARM_UP goes to `HOME_DEG`, all links in one straight line (FW:37, 141). Whether that is a safe stowed pose is a question below.

**Host workaround**
- `adapters/hardware.py`: refuse `ACTION` when the board is the v2 type (answer with a mechanism error). Drive the arm only with JOINTS through `excavate.py` (`arm.enabled: true`, after finding 4).

**Cannot protect against:** any other program or old host sending ACTION. Before the first ARM line arrives the host does not yet know the board is v2, so it should refuse until it knows.

### 4. `robot.yaml` describes a different arm. Confirmed.

| Joint (channel) | Board limits / home (FW:39-41) | `robot.yaml` limits / home |
|---|---|---|
| yaw (0) | 45..225 / 135 | 30..150 / 90 |
| shoulder (1) | 16..180 / 135 | 10..160 / 40 |
| elbow (2) | 30..260 / 200 | 20..180 / 170 |
| wrist, called "scoop" (3) | 40..250 / 135 | 0..180 / 160 |
| spare (4) | 0..180 / 90 | 0..180 / 90 |

The board clamps without a reply (FW:174). `BAD_ANGLE` is sent only outside 0..270 (0..180 for the spare).

**Host workaround (configuration)**
- `config/robot.yaml` `arm.joints`: set `servo_max_deg: 270` for the four arm joints and copy the limits and home values above, or tighter measured ones.
- Measure `zero_deg`, `sign`, link lengths, mount, and the dig and dump points. Reach and IK are wrong until then.
- `adapters/hardware.py`: reject and log an angle outside the configured limits instead of letting the board clamp it.

**Cannot protect against:** two copies of the limits drifting apart. The board does not report its limits. The limits in the firmware are not measured either (FW:59-60).

### 5. Current sensors not calibrated. Confirmed.
- `ZERO_MV` 1650 and `MV_PER_A` 100 are defaults (FW:53-54). Arm current = total - left - right (FW:218).
- All three pins at 0 V: each reads -16.5 A, so arm = +16.5 A. After 200 ms the board holds, and JOINTS is dropped from then on (FW:170, 222-228).
- Real zero at 2.5 V: each reads 8.5 A high, so arm reads 8.5 A low. An 8 A arm load shows as 0.
- If only some sensors are missing, the result differs and can be silently blind (negative values become 0, FW:219).

**Host workaround (partial)**
- `config/robot.yaml` `arm.current.sensors.*`: set `offset_mA` and `scale` from measurements. `autonomy/arm/current.py` already applies them.
- `excavate.py`: on real hardware, hold on lost current data. Today it slows down and continues (lines 284-288), trusting the board's limit.
- `current.py` or preflight: refuse to start if the at-rest readings are far from zero.

**Cannot protect against:** the board's own limit still uses the wrong constants. A saturated or unconnected input cannot be corrected in software. If the board holds at rest, only a firmware or wiring change helps.

### 6. First JOINTS after power-up or RELAX jumps. Confirmed.
- `attachServos` writes `cur` at once, with no slew (FW:91-103). At power-up `cur` is `HOME_DEG` (FW:236). After RELAX it is the last ordered angle.
- The first ACTION does the same (FW:138).

**Host workaround:** almost none. SPEED and JOINTS cannot change `cur` before attach.
- `autonomy/app.py` (Arm tab) and mission start: require the operator to confirm that the arm is placed at home (or at the last pose) and that people are clear.
- Avoid RELAX except as a last resort.

**Cannot protect against:** a board reset during a run, or an arm that has sagged. Needs firmware, or a mechanical rest at the home pose.

### 7. Host restart without a board reset. Confirmed in the source.
- JOINTS, SPEED, HOLD and RELAX numbers not above `lastJ` are ignored (FW:121). The host starts again at 0 (`adapters/hardware.py` `jseq`, also on reconnect). This includes the HOLD sent on emergency stop.
- A repeated ACTION number gets the stored reply without moving (FW:130-134). The mission starts at 0 again (`autonomy/mission.py:244`).
- Not confirmed: whether opening the serial port resets this board. That depends on the board's DTR/RTS wiring.

**Host workaround (good)**
- `adapters/hardware.py`: the ARM line carries `lastJ` (FW:274). Set `jseq = max(jseq, reported)` on every ARM line, and send no commands before the first one.
- Same file: send ACTION numbers as a per-start base (for example Unix time) plus the mission number, and translate replies back.

**Cannot protect against:** ARM lines not arriving (the board skips them when its transmit buffer is full, FW:274), or two programs driving the board.

### 8. No feedback, checksum, USB-loss stop or E-stop input. Confirmed, except the GPIO14 pulse.
- ARM reports `cur`, the ordered ramp (FW:274). So the host's tracking and stall checks in `excavate.py` cannot see a blocked joint.
- No checksum. `toInt` accepts damaged text (FW:145-157). A cut last value can pass as a small angle and be clamped to the minimum. A damaged, very large sequence number would block later commands.
- No timeout on host silence: the arm finishes its last move and keeps holding (FW:245-276).
- No pin is read as an E-stop.
- Elbow is on GPIO14 (FW:33). **The power-up pulse cannot be confirmed from source**; check it with a scope or with the elbow linkage disconnected.

**Host workaround**
- `adapters/hardware.py`: send small steps, and compare the ARM angles with what was sent.
- Software stop: ABORT and HOLD are already sent (`hardware.py` `emergency_stop`); this needs fix 7 to work after a restart. HOLD keeps the servos powered.

**Cannot protect against:** all four in full. They need firmware (checksum, host timeout), wiring (E-stop that cuts servo power) or other hardware (position feedback).

## New command the rover sends (2026-12-23)

The zone mission no longer pushes with the chassis. It stands still and sends `ACTION,<seq>,EXCAVATE` (name: `mission.zones.dig.action`), then waits up to
60 s for `DONE,<seq>,EXCAVATE`. The firmware read here does not know that command and answers `NACK,<seq>,UNKNOWN_ACTION`: EXCAVATE moves nothing, the rover logs it, does no
second scoop in that cycle and drives to dump. **At the dump it still sends `DUMP`, which this firmware carries out with the old-arm pose (finding 3): with `mechanism: true` the arm
does move, even though EXCAVATE is refused.** The firmware has to do the whole scoop (down, dig, up, stowed for driving) before it says DONE. After a switch to manual, when a dig is broken off,
times out or ends in any other NACK, and at Start / Retry after a Stop in the middle of a scoop, the rover sends `ARM_UP` before it drives (on this firmware: to `HOME_DEG`, and the first
command after power-up jumps there, finding 6). `NACK,<seq>,BUSY` = the rover stands still and asks again with a new number every 2 s. The new firmware should keep the codes `BUSY`,
`UNKNOWN_ACTION`, `LIMITS_NOT_CONFIRMED`, and answer `NACK,<seq>,ABORTED` when a scoop is stopped.
With `arm.enabled: true` the host moves the joints itself (`autonomy/arm/excavate.py`) instead of sending EXCAVATE.

## Questions for the owner

0. What is the excavate command called in the new arm firmware, and does it answer DONE only when the arm is stowed again?

1. May host software work around findings 1, 2, 4 and 7, with no firmware change?
2. Which current sensors are fitted on left, right and total? What voltage does each give at rest at the ESP32 pin, and how many mV per amp after any divider?
3. Does the E-stop cut servo power? If not, what does?
4. Which firmware is on the board now?
5. What supplies the servos (voltage, current rating, fuse)? Is GPIO39 wired to a divider, and with what ratio?
6. Servo model, stall current and safe stall time for each joint?
7. If the arm is powered off or relaxed, does it fall? Is there a rest it can sit on?
8. Is "all links in one straight line" (135/135/200/135) really safe as the stowed pose, on the rover and while driving?
9. Are the limits 45..225, 16..180, 30..260, 40..250 measured on the built arm? Which way is yaw 90?
10. Is the spare servo fitted, and is it 180 degrees?
11. If an arm task fails in competition mode, the mission drives on (`mission.py:601-603`). Is that acceptable if the arm may not be stowed?
12. May the firmware be changed later? Findings 1, 6 and 8 cannot be closed without firmware or wiring.
