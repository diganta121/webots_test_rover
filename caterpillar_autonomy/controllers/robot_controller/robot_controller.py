import cv2
import numpy as np
import pupil_apriltags as apriltag
from controller import Robot

# --- CONFIGURATION ---
# Target offset (distance_meters, angle_degrees) relative to AprilTag center
MARKER_CONFIG = {
    0: (1.2, 0.0),
    2: (0.5, 0.0),
    1: (0.7, 0.0)
}

WHEEL_RADIUS = 0.1       # Wheel radius in meters
AXLE_LENGTH = 0.4        # Distance between left and right wheel track in meters
MAX_SPEED = 6.28         # Maximum motor speed in rad/s
ARRIVE_THRESHOLD = 0.10  # Distance threshold to target (meters)

# --- INITIALIZATION ---
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# 1. Camera setup
cam = robot.getDevice("camera rgb")
cam.enable(timestep)
width, height = cam.getWidth(), cam.getHeight()
focal_length = (width / 2.0) / np.tan(cam.getFov() / 2.0)
camera_params = (focal_length, focal_length, width / 2.0, height / 2.0)

# 2. Encoders setup
left_encoder = robot.getDevice("front left wheel motor sensor")
right_encoder = robot.getDevice("front right wheel motor sensor")
left_encoder.enable(timestep)
right_encoder.enable(timestep)

# 3. IMU setup
imu = robot.getDevice("imu compass") 
imu.enable(timestep)

# 4. Motor setup (4-wheel drive configuration)
motor_names = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
motors = [robot.getDevice(n) for n in motor_names]
for m in motors:
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

# 5. AprilTag detector
finder = apriltag.Detector(families="tag36h11")

# --- NAVIGATION VARIABLES ---
target_rel_x = 0.0  # Local relative target X (+Right)
target_rel_z = 0.0  # Local relative target Z (+Forward)
active_id = 0
state = "SEARCH"

last_left_pos = None
last_right_pos = None


def set_wheel_speeds(left_spd: float, right_spd: float) -> None:
    """Applies clamped velocity outputs to 4 wheel motors."""
    l_c = np.clip(left_spd, -MAX_SPEED, MAX_SPEED)
    r_c = np.clip(right_spd, -MAX_SPEED, MAX_SPEED)
    motors[0].setVelocity(l_c)  # Front Left
    motors[2].setVelocity(l_c)  # Rear Left
    motors[1].setVelocity(r_c)  # Front Right
    motors[3].setVelocity(r_c)  # Rear Right


def get_target_from_tag(tag) -> tuple[float, float]:
    """Computes (x, z) relative position of target waypoint from detected AprilTag."""
    d_targ, ang_deg = MARKER_CONFIG[tag.tag_id]
    ang_rad = np.radians(ang_deg)
    
    # Target point in tag's coordinate system
    p_m = np.array([d_targ * np.sin(ang_rad), 0.0, d_targ * np.cos(ang_rad)])
    
    # Transform to camera coordinate frame (X: Right, Y: Down, Z: Forward)
    p_c = np.array(tag.pose_R) @ p_m + np.array(tag.pose_t).reshape(3)
    return float(p_c[0]), float(p_c[2])


def update_odometry(x_rel: float, z_rel: float, dl: float, dr: float) -> tuple[float, float]:
    """Updates target position relative to robot during blind movement using differential odometry."""
    dist_step = (dl + dr) / 2.0
    d_theta = (dr - dl) / AXLE_LENGTH  # Positive yaw change (turning left)
    
    # Mid-step translation in local frame before rotation
    dx_rob = dist_step * np.sin(d_theta / 2.0)
    dz_rob = dist_step * np.cos(d_theta / 2.0)
    
    # Subtract local shift
    x_shifted = x_rel - dx_rob
    z_shifted = z_rel - dz_rob
    
    # Rotate vector by -d_theta to align with new heading frame
    cos_t = np.cos(d_theta)
    sin_t = np.sin(d_theta)
    
    x_new = cos_t * x_shifted + sin_t * z_shifted
    z_new = -sin_t * x_shifted + cos_t * z_shifted
    return x_new, z_new


# --- MAIN CONTROL LOOP ---
while robot.step(timestep) != -1:
    # Read Encoders
    l_pos = left_encoder.getValue()
    r_pos = right_encoder.getValue()

    # Skip first step if sensor readings are not yet valid
    if np.isnan(l_pos) or np.isnan(r_pos):
        continue

    # Initialize encoder baselines on cold start
    if last_left_pos is None or last_right_pos is None:
        last_left_pos = l_pos
        last_right_pos = r_pos
        continue

    # Calculate step distances moved by left/right wheels (meters)
    dl = (l_pos - last_left_pos) * WHEEL_RADIUS
    dr = (r_pos - last_right_pos) * WHEEL_RADIUS

    # Update previous positions
    last_left_pos = l_pos
    last_right_pos = r_pos

    # 1. VISION UPDATE
    raw_img = cam.getImage()
    target_tag = None

    if raw_img is not None:
        frame = np.frombuffer(raw_img, np.uint8).reshape((height, width, 4))
        gray = cv2.cvtColor(frame, cv2.COLOR_BGRA2GRAY)
        
        tags = finder.detect(
            gray, 
            estimate_tag_pose=True, 
            camera_params=camera_params, 
            tag_size=0.05
        )
        target_tag = next((t for t in tags if t.tag_id == active_id), None)

    # 2. LOCAL TARGET TRACKING
    if target_tag is not None:
        # Visual lock re-anchors relative position accurately
        target_rel_x, target_rel_z = get_target_from_tag(target_tag)
    else:
        # Vision lost/blind zone: perform dead reckoning transformation
        target_rel_x, target_rel_z = update_odometry(target_rel_x, target_rel_z, dl, dr)

    # Relative target navigation geometry
    dist_to_go = np.hypot(target_rel_x, target_rel_z)
    bearing = np.arctan2(target_rel_x, target_rel_z)

    # 3. STATE MACHINE & CONTROLLER
    l_speed, r_speed = 0.0, 0.0

    if state == "SEARCH":
        # Turn in place to scan for marker
        l_speed, r_speed = 2.5, -2.5
        if target_tag is not None:
            print(f"[NAV] Tag {active_id} acquired. Switching to DRIVE.")
            state = "DRIVE"

    elif state == "DRIVE":
        if dist_to_go < ARRIVE_THRESHOLD:
            if active_id == 0:
                print("[MISSION] Reached Zone Entry. Searching for Tag 2...")
                active_id = 2
                state = "SEARCH"
            elif active_id == 2:
                print("[MISSION] Reached Excavation Site. Excavating...")
                active_id = 1
                state = "SEARCH"
            elif active_id == 1:
                print("[MISSION] Reached Dump Site. Mission Complete!")
                state = "FINISHED"
        else:
            # Proportional Controller for differential drive steering
            base_speed = 4.0
            kp_turn = 5.0
            
            # Reduce linear velocity when turning sharply
            speed_factor = max(0.2, np.cos(bearing))
            v_linear = base_speed * speed_factor
            
            l_speed = v_linear + (bearing * kp_turn)
            r_speed = v_linear - (bearing * kp_turn)

    elif state == "FINISHED":
        l_speed, r_speed = 0.0, 0.0

    # Apply Wheel Commands
    set_wheel_speeds(l_speed, r_speed)