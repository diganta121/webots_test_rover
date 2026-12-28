"""Detail text for every self-test step: what the step does, what it needs before you start, what it measures, the limits it judges by,
what it proposes and why, and what to do when it warns or fails.

The static text lives in INFO (one entry per step id, checked by tests/test_selftest_detail.py). The limits that the config sets
(`calibration:` in config/robot.yaml) are read live, so the panel shows the numbers in force on this rover, not the defaults written here.
The panel is drawn by autonomy/web/app.js (stDetail); this module only builds the text and the numbers, so the JS stays small.
"""

# Sections every step must have (non-empty). `todo` comes from selftest.META (the same text the result shows on a warning / failure).
SECTIONS = ("does", "needs", "measures", "proposes")

INFO = {
    "auto_check": dict(
        does="The rover compares what it was TOLD with what its sensors SAW: 3 s still, about 10 deg left and right, 0.3 m forward. The tag is the judge. It says right / WRONG / CHECK / "
             "not measured for each part, asks before a correction, repeats the moves to prove it, and takes a correction back when it does not help (at most 2 rounds).",
        needs="Wheels on the FLOOR, 1 m free all round (also behind the rover), a tag upright 1.5-3 m straight ahead, nobody in view, E-stop in the hand. It MOVES by itself after Start.",
        measures="Motor directions, encoders (dead, sign, side, scale), IMU (data, direction, size, bias), camera angle and height, tag size against the depth camera, visual odometry, LiDAR angle, "
                 "distances between tags against the arena file.",
        proposes="hardware.invert_turn / invert_forward / swap_sides / invert_left / invert_right, encoders.invert / swap_sides / counts_per_rev, imu.yaw_sign / gyro_scale, depth and camera pitch_deg / z_m, "
                 "lidar.yaw_deg / mirror. Never the tag size, never a tag position. Applied only after you confirm; kept only with Save fixes."),
    "links": dict(
        does="Checks that every board the rover needs is connected and talking: motor ESP32, LiDAR + IMU board, camera, mechanism.",
        needs="Nothing moves. Boards plugged in and powered; the Connections tab shows them.",
        measures="Which links answer (serial ports, TCP stream, camera frames) and whether the problems list is empty.",
        proposes="Nothing. It only reports; fix the connection, then run it again."),
    "rc": dict(
        does="Reads the iBUS channel 5 switch of the transmitter and checks that it toggles the rover between manual and autonomy.",
        needs="Transmitter on and bound. Operator flips CH5 to MANUAL (high) and back to AUTONOMY (low) when asked.",
        measures="CH5 value read in each switch position (must be above 1500 in manual, below in autonomy).",
        proposes="Nothing. The motor firmware uses CH5 as it is; a wrong mapping is a hardware fix."),
    "bandwidth": dict(
        does="Measures how many bytes per second the LiDAR needs against the link's capacity.",
        needs="LiDAR streaming (the step only reads the stream rate).",
        measures="Bytes per second of the LiDAR and the share of the serial link it uses.",
        proposes="Nothing. A full serial link drops IMU lines; the warning says to use the TCP stream."),
    "lidar_rate": dict(
        does="Counts LiDAR scans per second, points per scan and the angular coverage (10-degree sectors that have returns).",
        needs="LiDAR spinning, nothing special in front. Runs for a few seconds without moving the rover.",
        measures="Scans per second, points per scan, share of sectors with returns.",
        proposes="Nothing. A low rate is a power or link fault; SLAM and the safety corridor depend on it."),
    "lidar_axes": dict(
        does="Finds the LiDAR's front and its direction of rotation by scanning the room, then one object in front of the rover, then to its left. Only what is new counts.",
        needs="Rover not moved during the step. First no object (stand at least 1 m away), then ONE clear object (a box, your leg) 0.5 m directly in front, then 0.5 m to the LEFT. Each of the three scans waits for its own button.",
        measures="Sensor angle of each object (must be about 0 for front and about +90 for left, or the mirror image).",
        proposes="lidar.yaw_deg (zero offset) and lidar.mirror (rotation direction). Applied live; saved only with Save fixes."),
    "selfmask": dict(
        does="Stores a mask of the rover's OWN parts (arm, mast, cables) seen by the LiDAR and depth camera, so they never become obstacles. "
             "The optional pivot checks that the masked returns move with the rover.",
        needs="Rover STILL in open space: nothing but the rover's own parts within lidar_max_m of the LiDAR and depth_max_m of the depth camera. "
              "Arm / bucket in its driving position. The pivot option turns the rover about 35 degrees, so it needs wheels on the ground and free space.",
        measures="Bins of LiDAR angle and depth-image columns that stay the same over the capture; unmasked returns closer than lidar_max_m; "
                 "pivot: which returns moved with the rover.",
        proposes="selfmask.mask (the stored mask). Never applied by the quick check or the full self-test: run the step on its own to store it. "
                 "Refused when the mask would hide the world (more than calibration.mask_max_deg of the LiDAR or mask_max_depth_frac of the depth image)."),
    "imu": dict(
        does="Checks the selected IMU stream (BNO055 or RealSense): rate, calibration status and how much the heading wanders while the rover is still.",
        needs="Rover sitting still on the floor for a few seconds. Nothing is touched.",
        measures="Selected IMU source and rate (Hz), yaw wander in degrees while still, calibration status.",
        proposes="Nothing. Repeat after warm-up or run the IMU drift step if the heading wanders."),
    "imu_board": dict(
        does="Checks the BNO055 on the sensor board: present, in IMUPLUS mode (magnetometer OFF, as the rulebook requires), with a stored calibration. Skipped when no BNO055 source is connected.",
        needs="A BNO055-capable sensor board connected. Nothing moves.",
        measures="Board version (HELLO_ACK), BNO055 present (imu=1), operating mode, calibration status.",
        proposes="Nothing. This board-specific check does not apply to a RealSense-only IMU setup."),
    "imu_cal": dict(
        does="Calibrates the BNO055: gyro first (rover completely still), then accelerometer (tilts). Skipped when no BNO055 source is connected; RealSense has no sensor-board IMU_SAVE command.",
        needs="A BNO055-capable sensor board. Gyro: rover COMPLETELY STILL for a few seconds. Accelerometer: operator tilts it gently about 30 degrees in several directions. Wheels free to tilt.",
        measures="Calibration flags sys / gyro / accel (0 to 3 each), time taken, whether IMU_SAVE stored them.",
        proposes="Stores the BNO055 calibration on its board (IMU_SAVE). Nothing is written to the config."),
    "imu_mount": dict(
        does="Finds how the IMU is mounted on the rover: rest level, then a short forward push (or drive) and a turn by hand.",
        needs="Rover LEVEL and still for 2.5 s; then a firm push forward about 20 cm, or the rover drives forward 0.3 m by itself (wheels free). "
              "Then a turn LEFT by hand about 45 degrees within 3 s.",
        measures="The rotation matrix from the sensor frame to the rover frame, the peak acceleration of the push.",
        proposes="imu.mount_matrix (applied live). Needed before any heading is trusted on a rotated or tilted IMU."),
    "imu_axes": dict(
        does="Checks the IMU turn direction: a counter-clockwise turn must increase the yaw.",
        needs="Operator turns the rover counter-clockwise by hand about 45-90 degrees, level.",
        measures="Yaw change in degrees for the hand turn and its sign.",
        proposes="imu.yaw_sign (flipped when the sign is wrong). Applied live."),
    "gyro_scale": dict(
        does="Compares the gyro's rate with the change of attitude during a turn, to see whether the gyro reports rad/s or deg/s.",
        needs="Rover turns LEFT about 60 degrees on the spot (slowly, it stops by itself) or the operator turns it by hand about 90 degrees; flat floor.",
        measures="Ratio of attitude change to integrated gyro rate (1.00 = rad/s, 57.3 = deg/s) and the turn direction.",
        proposes="imu.gyro_scale (0.017453 for deg/s, 1.0 for rad/s). Refused when the rover turned the wrong way."),
    "imu_drift": dict(
        does="Measures the yaw drift of the IMU while the rover stands still (there is no magnetometer to correct it).",
        needs="Rover COMPLETELY still for 20 s, motors idle, nobody touching it. Operator presses Ready first.",
        measures="Drift in degrees per minute, and whether the two 10 s halves agree (steady drift vs warm-up).",
        proposes="imu.yaw_drift_deg_per_min (1.5 x the measured drift, at least 0.3). Applied live."),
    "imu_compare": dict(
        does="Compares the two IMUs (the RealSense D435i and the BNO055): noise, bias, bias drift and scale of each gyro against the other.",
        needs="Both IMUs streaming (imu.source bno055 or realsense). 20 s still, then a hand turn of about 90 degrees (about 5 s, smooth).",
        measures="Gyro noise, bias and bias drift of each IMU, scale of one against the other.",
        proposes="imu.fusion.noise_prior.bno055 and imu.fusion.noise_prior.realsense (the measured gyro noise, applied live). It also recommends imu.source (bno055 | realsense | fused) in the result."),
    "camera": dict(
        does="Checks the camera: frame rate, sharpness and brightness; optionally a tag at a tape-measured distance to check the range.",
        needs="Camera streaming. Optional: a tag in front of the camera and the distance from the lens measured with a tape.",
        measures="Frames per second, brightness, sharpness; range error of a tag if a distance is given.",
        proposes="Range error only: camera.hfov_rad (focal length) or vision.tag_size_m. Not proposed if the calibration file is in use."),
    "cam_focal": dict(
        does="Finds the camera's focal length (camera.hfov_rad) without a chessboard: one printed tag at three tape-measured distances.",
        needs="The PRINTED tag measured with a ruler (its real size is entered), tag facing the camera squarely, three distances measured from the lens.",
        measures="Tag corner distances at each measured range; the focal length that fits them.",
        proposes="camera.hfov_rad (applied live). Tag distances and visual odometry depend on it; the tag size is the one you measured, not guessed."),
    "cam_intrinsics": dict(
        does="Computes the lens model from a chessboard seen at many positions and angles.",
        needs="Printed flat chessboard (enter the inner corners and the square size in mm). 10+ sharp views filling the frame, moved slowly.",
        measures="Reprojection error, principal point, distortion of the lens.",
        proposes="camera.calibration_file (the lens model; the camera is rebuilt) and camera.hfov_rad from its focal length. The warning says when the principal point is far from the centre."),
    "cam_mount": dict(
        does="Finds the camera's pitch, height and yaw from several printed tags at MEASURED positions (calib_pattern in robot.yaml).",
        needs="The tags of calib_pattern placed exactly where robot.yaml says, in view of the camera, good light. At least 3 tags solved.",
        measures="Reprojection error (px), pitch spread across frames, camera pitch / height / yaw.",
        proposes="camera.pitch_deg, camera.z_m, camera.yaw_deg (applied live), with a RealSense the same for depth.*, and depth.roll_deg. Not applied when the fit is poor (rms > 3 px)."),
    "cam_yaw": dict(
        does="Finds the camera's yaw offset: a tag straight ahead on the rover's centre line must have a bearing of zero.",
        needs="A tag on the centre line, 1.5-3 m away, facing the camera squarely.",
        measures="Bearing of the tag in degrees.",
        proposes="camera.yaw_deg (applied live). A skewed camera makes the rover drive off to one side."),
    "filter_cal": dict(
        does="Measures the scatter of the tag fixes while the rover stands still: this is the tag measurement noise the pose filter should assume.",
        needs="Rover STILL 1.5-3 m from a tag, tag in view, nobody touches it for 10 s. Operator presses Ready first.",
        measures="Scatter of position (cm) and yaw (deg) of the fixes; each pose filter's error against the tag.",
        proposes="ekf.tag_sigma_pos0 / ekf.tag_sigma_yaw0 (applied live). Needs at least 20 fixes of one tag."),
    "cam_lidar": dict(
        does="Compares the camera and the LiDAR on one object: a tag whose pole is at LiDAR height.",
        needs="Tag 1-3 m away with its pole (or a post under it) in view of the LiDAR; the rover still.",
        measures="Bearing and range of the tag from the camera compared with the pole in the LiDAR scan.",
        proposes="lidar.yaw_deg (applied live). Range mismatch above 15 % is a warning: check vision.tag_size_m or the camera calibration."),
    "depth_floor": dict(
        does="Fits the floor plane in front of the depth camera. Sets the depth camera's height and pitch (needed for crater detection).",
        needs="Clear flat floor 0.5-3 m in front of the depth camera, nothing standing on it, rover still.",
        measures="Camera height (m), pitch (deg), sideways lean (deg), how far away the tags are still whole in the picture (RealSense), flatness (RMS of the fit, mm), repeatability of the height over several fits.",
        proposes="depth.z_m and depth.pitch_deg (applied live), with a RealSense the same for camera.* (one device, one mount). Refused when the plane is far from the mounted camera (a wall, not the floor)."),
    "depth_tag": dict(
        does="Compares the range of a flat tag from the picture with the depth camera at several distances: finds a wrong tag size, focal length or depth scale.",
        needs="Flat tag 1-3 m ahead facing the camera, rover still. Optional: the distance from the lens measured with a tape at each of 3 positions, "
              "and a field-of-view pivot of +-20 degrees (only when small motions are allowed).",
        measures="Tag range from the image vs depth at each distance; the scale between them; the tape distances if given.",
        proposes="vision.tag_size_m, camera.hfov_rad or tagdepth.depth_scale (applied live), depending on which one disagrees."),
    "yolo_cal": dict(
        does="Sets the camera pitch from one rock at a measured distance, so detections land at the right place on the map.",
        needs="ONE rock straight ahead, 1-2.5 m away, distance measured from the camera. YOLO model loaded.",
        measures="Image row of the rock's bottom and the distance entered.",
        proposes="camera.pitch_deg (applied live). A YOLO model that is not loaded is a failure."),
    "vo_check": dict(
        does="Drives the rover 0.6 m forward and compares the visual odometry with the reference distance.",
        needs="1 m of clear textured floor in front, wheels on the ground, good light. The rover drives at 0.12 m/s for 5 s. Operator measures the real distance if no truth is available.",
        measures="Visual odometry distance vs the reference (truth in the simulator, the entered measurement on the rover).",
        proposes="camera.z_m (after the Apply answer). Warns when VO cannot see the floor."),
    "vo_scale": dict(
        does="Drives the rover about 1.5 m straight toward a tag: visual odometry and the tag range must agree on the change.",
        needs="Textured floor, tag 3-3.5 m ahead and in view before and after, wheels on the ground, free space. The rover drives at 0.12 m/s, about 12 s.",
        measures="Change of range to the tag vs the visual odometry distance; which of camera height, pitch or tag size disagrees.",
        proposes="camera.z_m and vo.scale, each offered with the reason (answer Apply to set them)."),
    "motors": dict(
        does="Finds which motor command slot drives which side, and whether a side runs in reverse.",
        needs="WHEELS LIFTED (free in the air), power cut-off in reach. The step pulses the left slot and the right slot forward for 1.5 s each.",
        measures="Which wheels moved for each slot (operator answers 'what moved?').",
        proposes="hardware.swap_sides and hardware.invert_left / invert_right (applied live). Refused when both slots move the same side."),
    "encoders": dict(
        does="Checks the wheel encoders: each side turns forward, every encoder must count UP, both wheels of a side must agree. "
             "Optionally measures counts per wheel turn from a hand-turned wheel.",
        needs="WHEELS LIFTED (free in the air), power cut-off in reach. Each side turns forward for 2 s when the operator presses Go. "
              "Optional: turn one wheel with a working encoder exactly 5 full turns by hand.",
        measures="Count change per side and per wheel; sign; agreement of the wheels of one side; counts per turn if measured.",
        proposes="encoders.invert and encoders.counts_per_rev (applied live). Needs the motor firmware with ENC lines (v2)."),
    "turn_check": dict(
        does="Turns the rover 90 degrees left, then 90 degrees right, slowly, and measures the turn with the IMU, the gyro and a tag.",
        needs="Open floor 1 m around the rover, wheels on the ground, rover on its normal surface. About 17 degrees per second. Operator may measure the real angle.",
        measures="Turned angle per direction (IMU, gyro, tag), stop lag, the direction.",
        proposes="hardware.invert_turn and imu.yaw_sign (direction), imu.yaw_scale and imu.gyro_scale (size), cmd_model.w_gain and search.turn_stop_lag_s "
                 "(gain and stop lag). Applied live. The closed-loop turn guards stop it on a wrong sign (over 10 degrees) or an overshoot of 45 degrees."),
    "turn_cal": dict(
        does="Ramps the pivot PWM until the rover starts to turn, and measures the turn rate at that PWM.",
        needs="Open floor, rover on its normal surface, wheels on the ground. The rover pivots in short pulses from PWM 40 upward.",
        measures="PWM at which the rover starts to turn, the turn rate at that PWM.",
        proposes="search.turn_pwm and search.turn_rate_rad_s (applied live). Fails when it does not turn at PWM 220."),
    "watchdog": dict(
        does="Checks that the motor firmware stops the wheels when the host stops sending commands (the host's own deadman).",
        needs="Wheels raised or clear floor: the test commands a short drive and then stops sending. Operator presses Ready first.",
        measures="Time from the last command the host sent to the moment the wheels stop (measured by the host).",
        proposes="Nothing. The firmware adds its own 300 ms timeout; a failure means check the ESP32 watchdog."),
    "rear_cal": dict(
        does="Measures the small camera that looks backwards against the front camera. It finds a tag (turns on the spot if none is in view), then turns one slow lap with stops: the front camera "
             "measures the tag, half a lap later the rear camera, then the front camera again. After asking once it drives nearer and repeats the lap at one or two more distances. "
             "The turns come from the gyro and the wheels; no wall is used.",
        needs="Wheels on the FLOOR, rover 2.5-4 m in front of an upright tag, free floor to the tag and 1 m all round, E-stop in the hand. It TURNS by itself 3 s after it says so (Cancel stops it). "
              "vision.tag_size_m = the printed tag, and the front camera's position and tilt already measured. camera_rear.enabled: true, verified: false.",
        measures="Forward, sideways and height of the rear lens, its tilt, direction, field of view and distance scale, each with its uncertainty (95 %). At one height of tag the lens height can look like "
                 "tilt, and forward like scale: when the pictures cannot separate them it asks for the tape value instead of guessing.",
        proposes="camera_rear.x_m, y_m, z_m, pitch_deg, yaw_deg, hfov_rad and verified: true, all together or none. Shown first, kept only with Save fixes; used after the rover programs were restarted."),
    "mechanism": dict(
        does="Handshake with the mechanism ESP32 (arm and dump), stage 6 only.",
        needs="Mechanism board connected. Nothing moves.",
        measures="Answer to HELLO,1 (must be ESP32_MECHANISM).",
        proposes="Nothing. Servo limits are set in the mechanism settings (LIMITS_CONFIRMED)."),
}

# Live limits: (config key in calibration:, text). Read from the config at every snapshot so the panel shows the values in force.
_LIMITS = {
    "lidar_rate": lambda c: [f"fail below {c.get('lidar_min_hz', 3.0):g} scans/s, warn below {c.get('lidar_warn_hz', 5.0):g} scans/s",
                             f"warn below {c.get('lidar_min_points', 150)} points per scan"],
    "selfmask": lambda c: [f"the mask is refused when it would hide more than {c.get('mask_max_deg', 90):g} degrees of LiDAR or "
                           f"{c.get('mask_max_depth_frac', 0.3):g} of the depth image (that is the world)",
                           f"warn when more than {c.get('mask_near_warn', 5)} unmasked returns are closer than selfmask.lidar_max_m"],
    "imu": lambda c: [f"warn when the yaw wanders more than {c.get('imu_noise_warn_deg', 1.0):g} deg while still"],
    "imu_drift": lambda c: [f"warn above {c.get('drift_warn_deg_min', 3.0):g} deg/min, fail above {c.get('drift_fail_deg_min', 10.0):g} deg/min",
                            f"warn when the two 10 s halves differ by more than {c.get('drift_halves_ratio', 0.5):g} of the larger"],
    "rear_cal": lambda c: [f"nearest distance {(c.get('rear') or {}).get('near_m', 1.2):g} m, distances at least {c.get('focal_min_spread_m', 0.5):g} m apart",
                           f"warn, and nothing proposed, when front and rear still differ by more than {(c.get('rear') or {}).get('agree_deg', 2.0):g} deg or "
                           f"{100 * (c.get('rear') or {}).get('agree_range', 0.06):g} % of the distance"],
    "depth_floor": lambda c: [f"warn above {c.get('floor_rms_warn_m', 0.015) * 1000:.0f} mm flatness (RMS), fail above "
                              f"{c.get('floor_rms_fail_m', 0.03) * 1000:.0f} mm",
                              f"warn when the height scatters more than {c.get('floor_z_spread_m', 0.02) * 1000:.0f} mm between fits",
                              f"fail when the plane is more than {c.get('floor_max_pitch_change_deg', 25):g} deg from depth.pitch_deg "
                              f"or {c.get('floor_max_z_change_m', 0.3):g} m from depth.z_m"],
}


def live_limits(sid, cfg):
    """The limits this step judges by, from the config (`calibration:` section). Empty when the step has none of its own."""
    fn = _LIMITS.get(sid)
    if fn is None:
        return []
    return fn((cfg.get("calibration") or {}) if cfg is not None else {})


def _plain(v):
    """A measured value as JSON-safe text / number for the panel (numpy scalars, arrays and long lists are shortened)."""
    if v is None or isinstance(v, bool):
        return v
    if isinstance(v, int):
        return int(v)
    if not isinstance(v, str):
        try:
            return round(float(v), 4)
        except (TypeError, ValueError):
            pass
    s = str(v)
    return s if len(s) <= 160 else s[:157] + "..."


def detail_for(step, cfg=None, todo=""):
    """The detail of one step as the panel shows it: the four static sections, the live limits, the measured numbers of its last run,
    what to do when it warns or fails, and its result text."""
    sid = step["id"]
    info = INFO.get(sid, {})
    data = step.get("data") or {}
    numbers = [[str(k), _plain(v)] for k, v in data.items() if not isinstance(v, (list, dict, tuple))]
    return dict(
        does=info.get("does", step.get("desc", "")),
        needs=info.get("needs", ""),
        measures=info.get("measures", ""),
        proposes=info.get("proposes", ""),
        limits=live_limits(sid, cfg),
        numbers=numbers,
        todo=todo,
        result=step.get("msg", ""),
    )
