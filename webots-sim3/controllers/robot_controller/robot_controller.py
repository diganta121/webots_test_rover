import cv2 # cam follwoing code
import numpy as np
import pupil_apriltags as apriltag
from controller import Robot

# --- CONFIGURATION ---
MARKER_CONFIG = {0: (1.2, 0.0), 2: (0.5, 0.0), 1: (0.7, 0.0)}
WHEEL_RADIUS = 0.1  # Adjust to your robot's wheel radius in meters
AXLE_LENGTH = 0.4   # Adjust to the distance between left and right wheels

# --- INITIALIZATION ---
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Devices
cam = robot.getDevice("camera rgb")
cam.enable(timestep)
width, height = cam.getWidth(), cam.getHeight()
focal_length = (width / 2.0) / np.tan(cam.getFov() / 2.0)

# Encoders (Position Sensors)
left_encoder = robot.getDevice("front left wheel motor sensor")
right_encoder = robot.getDevice("front right wheel motor sensor")
left_encoder.enable(timestep)
right_encoder.enable(timestep)

# IMU/Compass for heading
imu = robot.getDevice("imu compass") 
imu.enable(timestep)

motors = [robot.getDevice(n) for n in ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]]
for m in motors:
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

finder = apriltag.Detector(families="tag36h11")

# --- NAVIGATION VARIABLES ---
target_rel_x = 0.0  # Target X relative to robot (Right is positive)
target_rel_z = 0.0  # Target Z relative to robot (Forward is positive)
active_id = 0
state = "SEARCH"
last_left_pos = 0.0
last_right_pos = 0.0

def get_target_from_tag(tag):
    """Returns the target point (x, z) in the robot's current coordinate frame"""
    d_targ, ang_deg = MARKER_CONFIG[tag.tag_id]
    ang_rad = np.radians(ang_deg)
    p_m = np.array([d_targ * np.sin(ang_rad), 0, d_targ * np.cos(ang_rad)])
    p_c = np.array(tag.pose_R) @ p_m + np.array(tag.pose_t).reshape(3)
    return p_c[0], p_c[2] # x, z

while robot.step(timestep) != -1:
    # 1. ODOMETRY UPDATE (Track movement since last step)
    l_pos = left_encoder.getValue()
    r_pos = right_encoder.getValue()
    
    # Distance moved by each wheel in meters
    dl = (l_pos - last_left_pos) * WHEEL_RADIUS
    dr = (r_pos - last_right_pos) * WHEEL_RADIUS
    dist_step = (dl + dr) / 2.0
    
    # Update last positions
    last_left_pos, l_pos
    last_right_pos, r_pos
    
    # Get current heading from Compass (returns [x, y, z] vector)
    # We use this to rotate our relative target point
    heading_vec = imu.getValues()
    angle = np.arctan2(heading_vec[0], heading_vec[2]) # Current robot yaw
    
    # 2. VISION UPDATE
    raw = cam.getImage()
    frame = np.frombuffer(raw, np.uint8).reshape((height, width, 4))
    gray = cv2.cvtColor(frame, cv2.COLOR_BGRA2GRAY)
    tags = finder.detect(gray, estimate_tag_pose=True, 
                         camera_params=(focal_length, focal_length, width/2, height/2), tag_size=0.05)
    
    target_tag = next((t for t in tags if t.tag_id == active_id), None)

    # 3. COORDINATE TRACKING
    if target_tag:
        # We see the tag! Reset our relative target point accurately
        target_rel_x, target_rel_z = get_target_from_tag(target_tag)
    else:
        # Tag lost (Blind Zone). Use Odometry to update the point
        # As robot moves forward (dist_step), the target point moves toward the robot (-dist_step)
        # We simplify here by assuming the robot is driving mostly straight in the blind zone
        target_rel_z -= dist_step
        # To be more accurate, if the robot turned, you'd apply a rotation matrix to target_rel_x/z here
        
    # 4. CONTROL
    dist_to_go = np.sqrt(target_rel_x**2 + target_rel_z**2)
    bearing = np.arctan2(target_rel_x, target_rel_z)

    l_speed, r_speed = 0.0, 0.0

    if state == "SEARCH":
        l_speed, r_speed = 3.0, -3.0
        if target_tag:
            state = "DRIVE"

    elif state == "DRIVE":
        if dist_to_go < 0.1: # Arrived within 10cm
            if active_id == 0:
                print("At Obstacle Zone Entry. Searching for Tag 2...")
                active_id = 2; state = "SEARCH"
            elif active_id == 2:
                print("excavate"); active_id = 1; state = "SEARCH"
            elif active_id == 1:
                print("dump"); state = "FINISHED"
        else:
            # P-Controller for steering
            l_speed = 5.0 + (bearing * 6.0)
            r_speed = 5.0 - (bearing * 6.0)

    elif state == "FINISHED":
        l_speed = r_speed = 0.0

    # Apply Motor Speeds
    motors[0].setVelocity(l_speed); motors[2].setVelocity(l_speed)
    motors[1].setVelocity(r_speed); motors[3].setVelocity(r_speed)

    # Update last encoder readings for next step
    last_left_pos = l_pos
    last_right_pos = r_pos