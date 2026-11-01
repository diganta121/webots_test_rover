
import cv2
import numpy as np
import math
import time
import itertools

from controller import Robot
from pupil_apriltags import Detector

# ============================================================
# CONFIGURATION
# ============================================================

# Marker ID -> distance and angle of the desired waypoint
# relative to the marker coordinate frame.
MARKER_CONFIG = {
    0: (1.2, 0.0),   # Work-area entry
    2: (0.5, 0.0),   # Excavation station
    1: (0.7, 0.0)    # Dump station
}

TAG_SIZE = 0.05

# Differential drive geometry
WHEEL_RADIUS = 0.1
AXLE_LENGTH = 0.4

# Stop at the configured waypoint, and also enforce a
# hard minimum distance from the actual marker.
ARRIVAL_RADIUS = 0.12
HARD_MARKER_STOP_DISTANCE = 0.30

# Navigation
SEARCH_SPEED = 1.5
MAX_AUTO_SPEED = 5.0
MIN_AUTO_SPEED = 0.7
STEERING_GAIN = 4.0
MAX_STEERING_CORRECTION = 3.0

# Blind navigation is only allowed with wheel encoders.
BLIND_TIMEOUT = 0.5

# Mission
TOTAL_CYCLES = 3
INITIAL_MARKER_ID = 0

# Simulated actuator duration when no ESP32 is connected.
SIM_EXCAVATE_SECONDS = 4.0
SIM_DUMP_SECONDS = 3.0

# Physical actuator timeout.
ACTION_TIMEOUT = 120.0
ACTION_ACK_TIMEOUT = 1.5
ACTION_MAX_RETRIES = 3

# Hardware connection
SERIAL_BAUD = 115200
SERIAL_SCAN_INTERVAL = 5.0
SERIAL_CONNECT_TIMEOUT = 6.0
HARDWARE_TIMEOUT = 1.5
PING_INTERVAL = 0.5

# FlySky override:
# CH5 > 1500 = manual override
# CH5 <= 1500 = autonomous
MANUAL_OVERRIDE_THRESHOLD = 1500

# ESP32 serial drive commands
DRIVE_SEND_INTERVAL = 0.05

# Convert Webots wheel velocity into ESP32 PWM.
PWM_MAX = 255

# Debug
STATUS_INTERVAL = 1.0
VISION_DEBUG = True


# ============================================================
# ROBOT INITIALIZATION
# ============================================================

robot = Robot()
timestep = int(robot.getBasicTimeStep())

print("\n========================================")
print("ROVER AUTONOMY CONTROLLER")
print("Webots + ESP32 + FlySky")
print("========================================")


# ============================================================
# SAFE DEVICE LOOKUP
# ============================================================

def get_device(name):
    try:
        device = robot.getDevice(name)
        if device is None:
            print("[DEVICE] Not available:", name)
        return device
    except Exception:
        print("[DEVICE] Not available:", name)
        return None


# ============================================================
# CAMERA
# ============================================================

camera = get_device("camera rgb")
camera_available = camera is not None

if camera_available:
    camera.enable(timestep)

    image_width = camera.getWidth()
    image_height = camera.getHeight()

    focal_length = (
        image_width / 2.0
    ) / math.tan(camera.getFov() / 2.0)

    camera_params = (
        focal_length,
        focal_length,
        image_width / 2.0,
        image_height / 2.0
    )

    print("[CAMERA] Initialized")
else:
    image_width = 0
    image_height = 0
    camera_params = None
    print("[WARNING] No camera: autonomous navigation unavailable")


# ============================================================
# WHEEL MOTORS
# ============================================================

MOTOR_NAMES = [
    "fl_wheel_joint",
    "fr_wheel_joint",
    "rl_wheel_joint",
    "rr_wheel_joint"
]

motors = [get_device(name) for name in MOTOR_NAMES]

if any(motor is None for motor in motors):
    raise RuntimeError("A required Webots wheel motor is missing")

for motor in motors:
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)

motor_max_velocity = [
    motor.getMaxVelocity() for motor in motors
]

print("[MOTORS] Four wheel motors initialized")


# ============================================================
# OPTIONAL ENCODERS
# ============================================================

left_encoder = get_device("front left wheel motor sensor")
right_encoder = get_device("front right wheel motor sensor")

encoders_available = (
    left_encoder is not None and
    right_encoder is not None
)

if encoders_available:
    left_encoder.enable(timestep)
    right_encoder.enable(timestep)
    print("[ODOMETRY] Encoders enabled")
else:
    print("[ODOMETRY] Encoders unavailable")


# ============================================================
# OPTIONAL IMU / COMPASS
# ============================================================

imu = get_device("imu compass")
imu_available = imu is not None

if imu_available:
    imu.enable(timestep)
    print("[IMU] Enabled")
else:
    print("[IMU] Unavailable; encoder odometry will be used")


# ============================================================
# APRILTAG DETECTOR
# ============================================================

detector = Detector(
    families="tag36h11",
    nthreads=2,
    quad_decimate=1.0,
    quad_sigma=0.0,
    refine_edges=1,
    decode_sharpening=0.25
)

print("[VISION] AprilTag detector ready")


# ============================================================
# SERIAL SUPPORT
# ============================================================

try:
    import serial
    from serial.tools import list_ports
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False
    print("[WARNING] pyserial not installed")
    print("Install using: pip install pyserial")


hardware = None
hardware_connected = False
hardware_last_rx = 0.0
hardware_last_pong = 0.0
hardware_last_scan = 0.0
hardware_last_ping = 0.0

receiver_ch5 = 1000
receiver_left = 0
receiver_right = 0

manual_override = False

rx_buffer = ""

ping_counter = itertools.count(1)
drive_counter = itertools.count(1)
action_counter = itertools.count(1)

last_drive_send = 0.0


# ============================================================
# SERIAL OUTPUT
# ============================================================

def serial_send(message):

    if not hardware_connected or hardware is None:
        return False

    try:
        hardware.write((message + "\n").encode("ascii"))
        return True
    except Exception as error:
        print("[SERIAL] Write failed:", error)
        return False


# ============================================================
# SERIAL LINE PROCESSING
# ============================================================

def process_serial_line(line):

    global hardware_last_rx
    global hardware_last_pong

    global receiver_ch5
    global receiver_left
    global receiver_right

    global manual_override

    global action_status
    global action_ack_time
    global action_done_time
    global action_error

    line = line.strip()

    if not line:
        return

    fields = line.split(",")

    # --------------------------------------------------------
    # Receiver telemetry
    # RC,ch5,left,right
    # --------------------------------------------------------

    if fields[0] == "RC" and len(fields) == 4:

        try:
            receiver_ch5 = int(fields[1])
            receiver_left = int(fields[2])
            receiver_right = int(fields[3])

            hardware_last_rx = time.monotonic()

            manual_override = (
                receiver_ch5 > MANUAL_OVERRIDE_THRESHOLD
            )

        except ValueError:
            pass

    # --------------------------------------------------------
    # Heartbeat
    # PONG,sequence
    # --------------------------------------------------------

    elif fields[0] == "PONG" and len(fields) >= 2:

        hardware_last_pong = time.monotonic()
        hardware_last_rx = hardware_last_pong

    # --------------------------------------------------------
    # Action accepted
    # ACK,sequence,ACTION
    # --------------------------------------------------------

    elif fields[0] == "ACK" and len(fields) >= 3:

        if action_pending is not None:

            try:
                received_seq = int(fields[1])
            except ValueError:
                return

            if received_seq == action_pending["seq"]:
                if fields[2] == action_pending["name"]:
                    action_status = "ACKED"
                    action_ack_time = time.monotonic()

                    print(
                        "[ACTION] Accepted:",
                        action_pending["name"],
                        "sequence:",
                        received_seq
                    )

    # --------------------------------------------------------
    # Action completed
    # DONE,sequence,ACTION
    # --------------------------------------------------------

    elif fields[0] == "DONE" and len(fields) >= 3:

        if action_pending is not None:

            try:
                received_seq = int(fields[1])
            except ValueError:
                return

            if received_seq == action_pending["seq"]:
                if fields[2] == action_pending["name"]:
                    action_status = "DONE"
                    action_done_time = time.monotonic()

                    print(
                        "[ACTION] Completed:",
                        action_pending["name"],
                        "sequence:",
                        received_seq
                    )

    # --------------------------------------------------------
    # Action rejected
    # NACK,sequence,reason
    # --------------------------------------------------------

    elif fields[0] == "NACK" and len(fields) >= 3:

        if action_pending is not None:

            try:
                received_seq = int(fields[1])
            except ValueError:
                return

            if received_seq == action_pending["seq"]:
                action_error = ",".join(fields[2:])
                action_status = "ERROR"

                print("[ACTION] Rejected:", action_error)


# ============================================================
# SERIAL INPUT
# ============================================================

def read_serial():

    global rx_buffer
    global hardware_connected
    global hardware

    if not hardware_connected or hardware is None:
        return

    try:

        waiting = hardware.in_waiting

        if waiting <= 0:
            return

        data = hardware.read(waiting).decode(
            "ascii",
            errors="ignore"
        )

        rx_buffer += data

        # Protect against a corrupted/incomplete stream.
        if len(rx_buffer) > 4096:
            rx_buffer = rx_buffer[-1024:]

        while "\n" in rx_buffer:

            line, rx_buffer = rx_buffer.split("\n", 1)

            process_serial_line(line)

    except Exception as error:

        print("[SERIAL] Read failure:", error)

        try:
            hardware.close()
        except Exception:
            pass

        hardware = None
        hardware_connected = False


# ============================================================
# SERIAL HANDSHAKE
# ============================================================

def connect_hardware():

    global hardware
    global hardware_connected
    global hardware_last_scan
    global hardware_last_pong
    global hardware_last_rx
    global rx_buffer

    if not SERIAL_AVAILABLE:
        return False

    hardware_last_scan = time.monotonic()

    print("[SERIAL] Searching for ESP32...")

    for port in list_ports.comports():

        candidate = None

        try:

            candidate = serial.Serial(
                port.device,
                SERIAL_BAUD,
                timeout=0,
                write_timeout=0.2
            )

            # Opening the ESP32 USB port may reset the board.
            time.sleep(2.0)

            candidate.reset_input_buffer()

            deadline = time.monotonic() + SERIAL_CONNECT_TIMEOUT
            next_hello = 0.0
            candidate_buffer = ""

            while time.monotonic() < deadline:

                now = time.monotonic()

                if now >= next_hello:

                    candidate.write(b"HELLO,1\n")
                    candidate.flush()

                    next_hello = now + 0.5

                waiting = candidate.in_waiting

                if waiting:

                    candidate_buffer += candidate.read(
                        waiting
                    ).decode("ascii", errors="ignore")

                    while "\n" in candidate_buffer:

                        line, candidate_buffer = (
                            candidate_buffer.split("\n", 1)
                        )

                        fields = line.strip().split(",")

                        if (
                            len(fields) >= 4 and
                            fields[0] == "HELLO_ACK" and
                            fields[1] == "1" and
                            fields[2] == "ESP32_ROVER" and
                            fields[3] == "1"
                        ):

                            hardware = candidate
                            hardware_connected = True

                            hardware_last_pong = time.monotonic()
                            hardware_last_rx = hardware_last_pong

                            rx_buffer = ""

                            print(
                                "[SERIAL] Handshake successful:",
                                port.device
                            )

                            return True

                time.sleep(0.01)

            candidate.close()

        except Exception as error:

            print(
                "[SERIAL] Could not use",
                port.device,
                error
            )

            if candidate is not None:
                try:
                    candidate.close()
                except Exception:
                    pass

    print("[SERIAL] No compatible ESP32 found")
    return False


# ============================================================
# HEARTBEAT
# ============================================================

def update_heartbeat():

    global hardware_last_ping
    global hardware_connected
    global hardware

    if not hardware_connected:
        return

    now = time.monotonic()

    if now - hardware_last_ping >= PING_INTERVAL:

        seq = next(ping_counter)

        if serial_send(f"PING,{seq}"):
            hardware_last_ping = now

    if now - hardware_last_pong > HARDWARE_TIMEOUT:

        print("[SERIAL] Heartbeat lost; disconnecting ESP32")

        try:
            hardware.close()
        except Exception:
            pass

        hardware = None
        hardware_connected = False


# ============================================================
# MOTOR CONTROL
# ============================================================

def stop_webots():

    for motor in motors:
        motor.setVelocity(0.0)


def set_webots_wheels(left, right):

    left = max(-MAX_AUTO_SPEED, min(MAX_AUTO_SPEED, left))
    right = max(-MAX_AUTO_SPEED, min(MAX_AUTO_SPEED, right))

    requested = [left, right, left, right]

    for i, motor in enumerate(motors):

        speed = max(
            -motor_max_velocity[i],
            min(motor_max_velocity[i], requested[i])
        )

        motor.setVelocity(speed)


def pwm_to_webots(left_pwm, right_pwm):

    left = (left_pwm / PWM_MAX) * MAX_AUTO_SPEED
    right = (right_pwm / PWM_MAX) * MAX_AUTO_SPEED

    set_webots_wheels(left, right)


def webots_to_pwm(speed):

    speed = max(-MAX_AUTO_SPEED, min(MAX_AUTO_SPEED, speed))

    return int(round(
        (speed / MAX_AUTO_SPEED) * PWM_MAX
    ))


def send_drive_to_esp(left, right):

    global last_drive_send

    if not hardware_connected:
        return

    now = time.monotonic()

    if now - last_drive_send < DRIVE_SEND_INTERVAL:
        return

    last_drive_send = now

    left_pwm = webots_to_pwm(left)
    right_pwm = webots_to_pwm(right)

    seq = next(drive_counter)

    serial_send(
        f"DRIVE,{seq},{left_pwm},{right_pwm}"
    )


def command_both(left, right):

    # Webots mirrors the exact autonomous command.
    set_webots_wheels(left, right)

    # Physical ESP32 receives the same command.
    if hardware_connected and not manual_override:
        send_drive_to_esp(left, right)


# ============================================================
# VISION: GRAYSCALE + BLACK/WHITE DETECTION
# ============================================================

def detect_tags():

    if not camera_available:
        return []

    raw = camera.getImage()

    if raw is None:
        return []

    frame = np.frombuffer(
        raw,
        dtype=np.uint8
    ).reshape((image_height, image_width, 4))

    # Main grayscale image.
    gray = cv2.cvtColor(
        frame,
        cv2.COLOR_BGRA2GRAY
    )

    # Separate duplicate for threshold processing.
    gray_duplicate = gray.copy()

    _, binary = cv2.threshold(
        gray_duplicate,
        0,
        255,
        cv2.THRESH_BINARY + cv2.THRESH_OTSU
    )

    binary_inverse = cv2.bitwise_not(binary)

    detection_images = [
        gray,
        binary,
        binary_inverse
    ]

    best = {}

    for image_index, test_image in enumerate(detection_images):

        try:

            found = detector.detect(
                test_image,
                estimate_tag_pose=True,
                camera_params=camera_params,
                tag_size=TAG_SIZE
            )

        except Exception as error:

            print("[VISION] Detector error:", error)
            continue

        for tag in found:

            if tag.tag_id not in MARKER_CONFIG:
                continue

            if tag.pose_R is None or tag.pose_t is None:
                continue

            translation = np.asarray(
                tag.pose_t
            ).reshape(3)

            # Reject impossible/invalid pose estimates.
            if not np.all(np.isfinite(translation)):
                continue

            distance = float(np.linalg.norm(translation))

            if distance <= 0.02 or distance > 10.0:
                continue

            # A lower hamming count and larger decision margin
            # generally indicate a better detection.
            score = (
                float(tag.decision_margin),
                -int(tag.hamming)
            )

            old = best.get(tag.tag_id)

            if old is None or score > old[0]:
                best[tag.tag_id] = (score, tag, image_index)

    results = [
        value[1] for value in best.values()
    ]

    if VISION_DEBUG and results:

        print(
            "[VISION] Found:",
            [
                (t.tag_id, round(float(np.linalg.norm(t.pose_t)), 2))
                for t in results
            ]
        )

    return results


# ============================================================
# TAG WAYPOINT
# ============================================================

def target_from_tag(tag):

    distance, angle_degrees = MARKER_CONFIG[tag.tag_id]

    angle = math.radians(angle_degrees)

    # Desired waypoint relative to tag.
    point_tag = np.array([
        distance * math.sin(angle),
        0.0,
        distance * math.cos(angle)
    ])

    rotation = np.asarray(tag.pose_R)
    translation = np.asarray(tag.pose_t).reshape(3)

    point_camera = rotation @ point_tag + translation

    target_x = float(point_camera[0])
    target_z = float(point_camera[2])

    marker_distance = float(np.linalg.norm(translation))

    return target_x, target_z, marker_distance


# ============================================================
# ODOMETRY
# ============================================================

previous_left_position = None
previous_right_position = None
previous_heading = None

def read_heading():

    if not imu_available:
        return None

    try:

        # InertialUnit
        if hasattr(imu, "getRollPitchYaw"):

            rpy = imu.getRollPitchYaw()

            if rpy is not None:
                return float(rpy[2])

        # Compass fallback. This assumes the same axis convention
        # as the original controller.
        values = imu.getValues()

        return math.atan2(
            values[0],
            values[2]
        )

    except Exception:
        return None


def read_odometry_delta():

    global previous_left_position
    global previous_right_position
    global previous_heading

    dl = 0.0
    dr = 0.0
    dtheta = 0.0

    encoder_delta_available = False

    # Always update encoder baselines every simulation step.
    if encoders_available:

        left_now = left_encoder.getValue()
        right_now = right_encoder.getValue()

        if (
            previous_left_position is not None and
            previous_right_position is not None
        ):

            dl = (
                left_now - previous_left_position
            ) * WHEEL_RADIUS

            dr = (
                right_now - previous_right_position
            ) * WHEEL_RADIUS

            encoder_delta_available = True

        previous_left_position = left_now
        previous_right_position = right_now

    # Encoder-based heading estimate.
    if encoder_delta_available:

        dtheta = (dr - dl) / AXLE_LENGTH

    # Prefer IMU delta when available.
    heading_now = read_heading()

    if heading_now is not None:

        if previous_heading is not None:

            imu_delta = math.atan2(
                math.sin(heading_now - previous_heading),
                math.cos(heading_now - previous_heading)
            )

            dtheta = imu_delta

        previous_heading = heading_now

    distance = (dl + dr) / 2.0

    return distance, dtheta, encoder_delta_available


def transform_target_by_odometry(x, z, distance, dtheta):

    # Coordinates:
    # X = right
    # Z = forward
    #
    # Move the target relative to the robot, then rotate it
    # into the new robot frame.

    z -= distance

    c = math.cos(dtheta)
    s = math.sin(dtheta)

    new_x = c * x - s * z
    new_z = s * x + c * z

    return new_x, new_z


# ============================================================
# MISSION STATE MACHINE
# ============================================================

STATE_NAV_ENTRY = "NAV_ENTRY"
STATE_NAV_EXCAVATE = "NAV_EXCAVATE"
STATE_ACTION_EXCAVATE = "ACTION_EXCAVATE"
STATE_NAV_DUMP = "NAV_DUMP"
STATE_ACTION_DUMP = "ACTION_DUMP"
STATE_FINISHED = "FINISHED"
STATE_FAULT = "FAULT"

mission_state = STATE_NAV_ENTRY

active_marker = INITIAL_MARKER_ID

completed_cycles = 0

target_x = 0.0
target_z = 0.0

last_tag_seen = 0.0

mission_fault = ""

action_pending = None
action_status = None
action_ack_time = 0.0
action_done_time = 0.0
action_error = ""

simulated_action_end = 0.0


def set_fault(reason):

    global mission_state
    global mission_fault

    mission_fault = reason
    mission_state = STATE_FAULT

    print("[MISSION FAULT]", reason)

    stop_webots()

    if hardware_connected:
        serial_send(f"STOP,{next(drive_counter)}")


def begin_action(action_name):

    global action_pending
    global action_status
    global action_ack_time
    global action_done_time
    global action_error
    global simulated_action_end

    seq = next(action_counter)

    action_pending = {
        "seq": seq,
        "name": action_name,
        "sent": time.monotonic(),
        "retries": 0
    }

    action_status = "WAIT_ACK"
    action_ack_time = 0.0
    action_done_time = 0.0
    action_error = ""

    if hardware_connected:

        serial_send(
            f"ACTION,{seq},{action_name}"
        )

        print(
            "[MISSION] Sent action:",
            action_name,
            "sequence:",
            seq
        )

    else:

        duration = (
            SIM_EXCAVATE_SECONDS
            if action_name == "EXCAVATE"
            else SIM_DUMP_SECONDS
        )

        simulated_action_end = time.monotonic() + duration

        action_status = "SIMULATING"

        print(
            "[SIM ACTION]",
            action_name,
            "for",
            duration,
            "seconds"
        )


def update_action():

    global action_status
    global action_pending

    if action_pending is None:
        return "ERROR"

    now = time.monotonic()

    # Webots-only simulation.
    if action_status == "SIMULATING":

        if now >= simulated_action_end:
            action_status = "DONE"

        return action_status

    # Wait for ESP32 ACK.
    if action_status == "WAIT_ACK":

        elapsed = now - action_pending["sent"]

        if elapsed >= ACTION_ACK_TIMEOUT:

            if action_pending["retries"] < ACTION_MAX_RETRIES:

                action_pending["retries"] += 1
                action_pending["sent"] = now

                seq = action_pending["seq"]
                name = action_pending["name"]

                serial_send(
                    f"ACTION,{seq},{name}"
                )

                print(
                    "[ACTION] Retrying:",
                    name,
                    action_pending["retries"]
                )

            else:

                action_status = "ERROR"
                return "ERROR"

        return action_status

    # ESP32 accepted the action; wait for DONE.
    if action_status == "ACKED":

        if now - action_ack_time > ACTION_TIMEOUT:

            action_status = "ERROR"
            action_error = "Action completion timeout"

            return "ERROR"

        return action_status

    if action_status == "DONE":
        action_pending = None
        return "DONE"

    if action_status == "ERROR":
        return "ERROR"

    return action_status


# ============================================================
# MISSION TRANSITIONS
# ============================================================

def transition_to(state, marker=None):

    global mission_state
    global active_marker
    global target_x
    global target_z
    global last_tag_seen

    mission_state = state

    if marker is not None:
        active_marker = marker

    target_x = 0.0
    target_z = 0.0
    last_tag_seen = 0.0

    print(
        "[MISSION] State:",
        mission_state,
        "| Marker:",
        active_marker,
        "| Cycle:",
        completed_cycles,
        "/",
        TOTAL_CYCLES
    )


def on_marker_arrival():

    global mission_state

    if mission_state == STATE_NAV_ENTRY:

        print("[MISSION] Work-area entry reached")

        transition_to(
            STATE_NAV_EXCAVATE,
            marker=2
        )

    elif mission_state == STATE_NAV_EXCAVATE:

        print("[MISSION] Excavation station reached")

        stop_webots()

        if hardware_connected:
            serial_send(f"STOP,{next(drive_counter)}")

        begin_action("EXCAVATE")

        transition_to(STATE_ACTION_EXCAVATE)

    elif mission_state == STATE_NAV_DUMP:

        print("[MISSION] Dump station reached")

        stop_webots()

        if hardware_connected:
            serial_send(f"STOP,{next(drive_counter)}")

        begin_action("DUMP")

        transition_to(STATE_ACTION_DUMP)


def on_action_finished():

    global completed_cycles

    if mission_state == STATE_ACTION_EXCAVATE:

        print("[MISSION] Excavation completed")

        transition_to(
            STATE_NAV_DUMP,
            marker=1
        )

    elif mission_state == STATE_ACTION_DUMP:

        completed_cycles += 1

        print(
            "[MISSION] Dump completed. Cycle:",
            completed_cycles,
            "/",
            TOTAL_CYCLES
        )

        if completed_cycles >= TOTAL_CYCLES:

            transition_to(STATE_FINISHED)

            stop_webots()

            if hardware_connected:
                serial_send(f"STOP,{next(drive_counter)}")

            print("[MISSION] THREE CYCLES COMPLETE")

        else:

            # Return to excavation station for next cycle.
            transition_to(
                STATE_NAV_EXCAVATE,
                marker=2
            )


# ============================================================
# AUTONOMOUS NAVIGATION
# ============================================================

def autonomous_drive(tags, odom_distance, odom_heading,
                     encoder_delta_available):

    global target_x
    global target_z
    global last_tag_seen

    if not camera_available:
        return 0.0, 0.0

    if mission_state in (
        STATE_FINISHED,
        STATE_FAULT,
        STATE_ACTION_EXCAVATE,
        STATE_ACTION_DUMP
    ):
        return 0.0, 0.0

    target_tag = next(
        (
            tag for tag in tags
            if tag.tag_id == active_marker
        ),
        None
    )

    now = time.monotonic()

    # --------------------------------------------------------
    # TAG DETECTED
    # --------------------------------------------------------

    if target_tag is not None:

        target_x, target_z, marker_distance = (
            target_from_tag(target_tag)
        )

        last_tag_seen = now

        # Hard collision-prevention distance.
        if marker_distance <= HARD_MARKER_STOP_DISTANCE:

            print("[SAFETY] Hard marker stop")

            return 0.0, 0.0

        distance_to_waypoint = math.hypot(
            target_x,
            target_z
        )

        if distance_to_waypoint <= ARRIVAL_RADIUS:

            on_marker_arrival()

            return 0.0, 0.0

    # --------------------------------------------------------
    # TAG LOST
    # --------------------------------------------------------

    else:

        # Without encoders, translation during a blind period
        # cannot be estimated. Stop immediately.
        if not encoders_available:

            return 0.0, 0.0

        if last_tag_seen == 0.0:
            return SEARCH_SPEED, -SEARCH_SPEED

        if now - last_tag_seen > BLIND_TIMEOUT:

            return 0.0, 0.0

        target_x, target_z = transform_target_by_odometry(
            target_x,
            target_z,
            odom_distance,
            odom_heading
        )

    # --------------------------------------------------------
    # DRIVE TO WAYPOINT
    # --------------------------------------------------------

    distance = math.hypot(target_x, target_z)

    bearing = math.atan2(
        target_x,
        target_z
    )

    if distance <= ARRIVAL_RADIUS:
        return 0.0, 0.0

    # Target behind robot: rotate/search rather than reverse
    # blindly towards a marker.
    if target_z <= 0.0:
        return -SEARCH_SPEED, SEARCH_SPEED

    base_speed = min(
        MAX_AUTO_SPEED,
        max(MIN_AUTO_SPEED, distance * 1.5)
    )

    # Slow down as the waypoint approaches.
    if distance < 0.6:
        base_speed *= max(0.25, distance / 0.6)

    correction = max(
        -MAX_STEERING_CORRECTION,
        min(
            MAX_STEERING_CORRECTION,
            STEERING_GAIN * bearing
        )
    )

    left = base_speed + correction
    right = base_speed - correction

    maximum = max(
        abs(left),
        abs(right),
        MAX_AUTO_SPEED
    )

    if maximum > MAX_AUTO_SPEED:

        scale = MAX_AUTO_SPEED / maximum

        left *= scale
        right *= scale

    return left, right


# ============================================================
# ACTION STATE MACHINE UPDATE
# ============================================================

def update_mission_action():

    if mission_state not in (
        STATE_ACTION_EXCAVATE,
        STATE_ACTION_DUMP
    ):
        return

    result = update_action()

    if result == "DONE":

        on_action_finished()

    elif result == "ERROR":

        set_fault(
            action_error or
            "ESP32 action was not acknowledged or completed"
        )


# ============================================================
# HARDWARE MODE SELECTION
# ============================================================

def handle_manual_override():

    # The ESP32 itself controls the physical motors while
    # CH5 > 1500. Webots mirrors the receiver's PWM commands.

    if not hardware_connected:
        return False

    if not manual_override:
        return False

    if time.monotonic() - hardware_last_rx > HARDWARE_TIMEOUT:

        stop_webots()
        return True

    pwm_to_webots(
        receiver_left,
        receiver_right
    )

    return True


# ============================================================
# INITIAL STATUS
# ============================================================

last_status = 0.0

print("[MISSION] Initial state:", mission_state)
print("[MISSION] Planned cycles:", TOTAL_CYCLES)

if not camera_available:
    print("[WARNING] Autonomous mission cannot start without camera")


# ============================================================
# MAIN CONTROL LOOP
# ============================================================

while robot.step(timestep) != -1:

    now = time.monotonic()

    # --------------------------------------------------------
    # SERIAL COMMUNICATION
    # --------------------------------------------------------

    if hardware_connected:

        read_serial()
        update_heartbeat()

    elif (
        SERIAL_AVAILABLE and
        now - hardware_last_scan >= SERIAL_SCAN_INTERVAL
    ):

        connect_hardware()

    # --------------------------------------------------------
    # ALWAYS UPDATE ACTION ACK/DONE STATUS
    # --------------------------------------------------------

    update_mission_action()

    # --------------------------------------------------------
    # HARDWARE MANUAL OVERRIDE
    # --------------------------------------------------------

    if handle_manual_override():

        # Manual override has priority over autonomous driving.
        # Do not update navigation while the operator is driving.
        if now - last_status >= STATUS_INTERVAL:

            print(
                "[MODE] MANUAL OVERRIDE",
                "| CH5:",
                receiver_ch5,
                "| LEFT:",
                receiver_left,
                "| RIGHT:",
                receiver_right
            )

            last_status = now

        continue

    # --------------------------------------------------------
    # FAILSAFE IF HARDWARE CONNECTION HAS GONE STALE
    # --------------------------------------------------------

    if hardware_connected:

        if now - hardware_last_pong > HARDWARE_TIMEOUT:

            stop_webots()
            continue

    # --------------------------------------------------------
    # FINISHED / FAULT
    # --------------------------------------------------------

    if mission_state in (
        STATE_FINISHED,
        STATE_FAULT
    ):

        stop_webots()

        if hardware_connected:
            serial_send(f"STOP,{next(drive_counter)}")

        continue

    # --------------------------------------------------------
    # READ ODOMETRY EVERY STEP
    # --------------------------------------------------------

    odom_distance, odom_heading, encoder_delta_available = (
        read_odometry_delta()
    )

    # --------------------------------------------------------
    # ACTION RUNNING
    # --------------------------------------------------------

    if mission_state in (
        STATE_ACTION_EXCAVATE,
        STATE_ACTION_DUMP
    ):

        stop_webots()

        if hardware_connected:
            send_drive_to_esp(0.0, 0.0)

        continue

    # --------------------------------------------------------
    # AUTONOMOUS VISION
    # --------------------------------------------------------

    tags = detect_tags()

    left_speed, right_speed = autonomous_drive(
        tags,
        odom_distance,
        odom_heading,
        encoder_delta_available
    )

    # --------------------------------------------------------
    # COMMAND WEBOTS AND PHYSICAL ESP32
    # --------------------------------------------------------

    command_both(
        left_speed,
        right_speed
    )

    # --------------------------------------------------------
    # DEBUG STATUS
    # --------------------------------------------------------

    if now - last_status >= STATUS_INTERVAL:

        print(
            "[STATUS]",
            "MODE=AUTO",
            "STATE=", mission_state,
            "MARKER=", active_marker,
            "CYCLE=", completed_cycles,
            "HARDWARE=", hardware_connected,
            "IMU=", imu_available,
            "ENCODERS=", encoders_available,
            "SPEED=", round(left_speed, 2),
            round(right_speed, 2)
        )

        last_status = now


# ============================================================
# SHUTDOWN
# ============================================================

stop_webots()

if hardware_connected:
    serial_send(f"STOP,{next(drive_counter)}")

    try:
        hardware.close()
    except Exception:
        pass

print("[SYSTEM] Controller shutdown")
