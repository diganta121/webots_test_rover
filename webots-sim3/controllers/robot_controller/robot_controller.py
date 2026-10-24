import cv2
import numpy as np
import math
import sys
from pathlib import Path
from controller import Robot

# ============================================================================
# 1. COMPONENT INTEGRATION
# ============================================================================
abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../../../") 

try:
    from components.course.cubic_spline_course.cubic_spline_course import CubicSplineCourse
    from components.control.stanley.stanley_controller import StanleyController
    from components.vehicle.vehicle_specification import VehicleSpecification
    from components.state.state import State 
    COMPONENTS_LOADED = True
    print("SUCCESS: Components linked successfully.")
except ImportError as e:
    print(f"IMPORT ERROR: Check folder structure. {e}")
    COMPONENTS_LOADED = False

class RobotState:
    def __init__(self, x, y, yaw, v):
        self.x, self.y, self.yaw, self.v = x, y, yaw, v
    def get_x_m(self): return self.x
    def get_y_m(self): return self.y
    def get_yaw_rad(self): return self.yaw
    def get_speed_mps(self): return self.v

# ============================================================================
# 2. CONFIGURATION & COORDINATES (Fixed 200,200 Offset)
# ============================================================================
class Config:
    WHEEL_RADIUS = 0.04 
    WINDOW_WIDTH, WINDOW_HEIGHT = 900, 500
    SCALE = 60  # Adjusted scale for better visibility
    COLOR_BG = (15, 15, 15)
    COLOR_GRID = (35, 35, 35)
    MIN_DIST_BETWEEN_POINTS = 0.3

class CoordTransform:
    @staticmethod
    def world_to_screen(wx, wy):
        # Centering (0,0) in the middle of the window
        sx = int((Config.WINDOW_WIDTH / 2) + (wx * Config.SCALE))
        sy = int((Config.WINDOW_HEIGHT / 2) - (wy * Config.SCALE))
        return sx, sy

    @staticmethod
    def screen_to_world(sx, sy):
        wx = (sx - (Config.WINDOW_WIDTH / 2)) / Config.SCALE
        wy = ((Config.WINDOW_HEIGHT / 2) - sy) / Config.SCALE
        return wx, wy

# ============================================================================
# 3. ROBOT HARDWARE INTERFACE (Fixed Motion Logic)
# ============================================================================
class RobotController:
    def __init__(self, robot, timestep):
        self.robot = robot
        self.motors = [robot.getDevice(n) for n in ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]]
        for m in self.motors:
            if m: 
                m.setPosition(float('inf'))
                m.setVelocity(0.0)
        
        self.imu = robot.getDevice("imu compass")
        if self.imu: self.imu.enable(timestep)
        self.left_enc = robot.getDevice("front left wheel motor sensor")
        self.right_enc = robot.getDevice("front right wheel motor sensor")
        if self.left_enc: self.left_enc.enable(timestep)
        if self.right_enc: self.right_enc.enable(timestep)
        
        self.spec = VehicleSpecification() if COMPONENTS_LOADED else None
        self.raw_x, self.raw_y, self.raw_t = 0.0, 0.0, 0.0
        self.last_l, self.last_r = 0, 0
        self.current_v = 0.0
        self.init_sync = False

    def update_odometry(self, off_x, off_y, off_t):
        cl, cr = self.left_enc.getValue(), self.right_enc.getValue()
        if np.isnan(cl) or np.isnan(cr): return 0, 0, 0, 0
        
        if not self.init_sync:
            self.last_l, self.last_r = cl, cr
            self.init_sync = True

            obs_screen = self.world_to_screen(robot_x, robot_y, ox, oy)
            radius_px = int(radius * Config.RADAR_SCALE)
            if 0 <= obs_screen[0] < Config.RADAR_SIZE and 0 <= obs_screen[1] < Config.RADAR_SIZE:
                cv2.circle(canvas, obs_screen, radius_px, (0, 0, 180), 2)
        
        # Draw planned path
        if len(planner.current_path) > 1:
            for i in range(len(planner.current_path) - 1):
                p1 = self.world_to_screen(robot_x, robot_y, *planner.current_path[i])
                p2 = self.world_to_screen(robot_x, robot_y, *planner.current_path[i+1])
                cv2.line(canvas, p1, p2, (255, 0, 255), 2)
        
        # Draw trail
        if len(trail) > 1:
            for i in range(len(trail) - 1):
                p1 = self.world_to_screen(robot_x, robot_y, *trail[i])
                p2 = self.world_to_screen(robot_x, robot_y, *trail[i+1])
                if (0 <= p1[0] < Config.RADAR_SIZE and 0 <= p1[1] < Config.RADAR_SIZE and
                    0 <= p2[0] < Config.RADAR_SIZE and 0 <= p2[1] < Config.RADAR_SIZE):
                    cv2.line(canvas, p1, p2, (0, 150, 0), 2)
        
        # Draw waypoints
        for i in range(waypoint_mgr.count()):
            wx, wy = waypoint_mgr.get_waypoint(i)
            wp_screen = self.world_to_screen(robot_x, robot_y, wx, wy)
            
            if 0 <= wp_screen[0] < Config.RADAR_SIZE and 0 <= wp_screen[1] < Config.RADAR_SIZE:
                if i == current_wp:
                    cv2.circle(canvas, wp_screen, 10, (0, 255, 255), -1)
                    cv2.circle(canvas, wp_screen, 12, (0, 255, 255), 2)
                else:
                    cv2.circle(canvas, wp_screen, 8, (255, 255, 0), -1)
                cv2.putText(canvas, str(i), (wp_screen[0]-5, wp_screen[1]+5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
        
        # Draw robot
        cv2.circle(canvas, center, 12, (0, 255, 0), -1)
        
        # Draw heading arrow
        arrow_end = (int(center[0] + 25 * np.cos(robot_theta)),
                    int(center[1] - 25 * np.sin(robot_theta)))
        cv2.arrowedLine(canvas, center, arrow_end, (255, 255, 255), 2)
        
        # Status text
        mode_color = (0, 255, 255) if mode[0] == "EDIT" else (0, 255, 0)
        info = [
            f"MODE: {mode[0]}",
            f"Pos: ({robot_x:.2f}, {robot_y:.2f})",
            f"Heading: {np.degrees(robot_theta):.1f}°",
            f"WP: {current_wp}/{waypoint_mgr.count()}",
            f"Obstacles: {len(planner.obstacles)}"
        ]
        
        y_off = 20
        for line in info:
            cv2.putText(canvas, line, (10, y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.5, mode_color, 1)
            y_off += 20
        
        # Instructions in EDIT mode
        if mode[0] == "EDIT":
            instructions = [
                "Click: Add waypoint",
                "SPACE: Start/Stop",
                "C: Clear waypoints",
                "R: Reset position"
            ]
            x = Config.RADAR_SIZE - 180
            y = 20
            for i, text in enumerate(instructions):
                cv2.putText(canvas, text, (x, y + i*18),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 0), 1)
        
        cv2.imshow(self.window_name, canvas)

# ============================================================================
# MAIN PROGRAM
# ============================================================================
def main():
    Logger.log("SYSTEM", "=== INTEGRATED NAVIGATION SYSTEM ===", "SUCCESS")
    
    # Initialize robot
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    
    # Initialize camera and AprilTag detector
    camera = robot.getDevice("camera rgb")
    camera.enable(timestep)
    finder = apriltag.Detector(families=Config.TAG_FAMILY)
    
    # Initialize components
    waypoint_mgr = WaypointManager()
    display_mgr = DisplayManager()
    controller = RobotController(robot, timestep)
    planner = PathPlanner()
    tag_fusion = AprilTagFusion(camera, finder, timestep)
    
    # Robot state
    robot_x = 0.0
    robot_y = 0.0
    robot_theta = 0.0
    
    # Navigation state
    current_wp = 0
    mode = ["EDIT"]
    trail = []
    
    # Timing
    replan_timer = 0.0
    last_debug = 0.0
    
    # Setup window
    cv2.namedWindow(display_mgr.window_name)
    cv2.setMouseCallback(display_mgr.window_name, display_mgr.mouse_callback,
                        (waypoint_mgr, mode, robot_x, robot_y))
    
    Logger.log("INFO", "Controls: Click=Add WP | SPACE=Start/Stop | C=Clear | R=Reset", "INIT")
    
    # Main loop
    try:
        while robot.step(timestep) != -1:
            current_time = robot.getTime()
            
            # Update odometry (FIXED from sim2)
            robot_x, robot_y, robot_theta = controller.update_odometry(
                robot_x, robot_y, robot_theta
            )
            
            # AprilTag fusion (from sim1)
            robot_x, robot_y, robot_theta, tag_detected = tag_fusion.update_pose_from_tags(
                robot_x, robot_y, robot_theta, current_time
            )
            
            # Update trail
            if not trail or np.linalg.norm(np.array([robot_x, robot_y]) - np.array(trail[-1])) > 0.05:
                trail.append((robot_x, robot_y))
                if len(trail) > 500:
                    trail.pop(0)
            
            planner.path_history.append((robot_x, robot_y))
            
            # Obstacle detection
            obstacle_detected = controller.detect_obstacles(robot_x, robot_y, robot_theta, planner)
            
            # Navigation logic
            if mode[0] == "NAVIGATE":
                if waypoint_mgr.count() > 0 and current_wp < waypoint_mgr.count():
                    target_x, target_y = waypoint_mgr.get_waypoint(current_wp)
                    
                    # Replan periodically or on obstacle
                    if current_time - replan_timer > 0.5 or obstacle_detected:
                        planner.plan_path(robot_x, robot_y, target_x, target_y)
                        replan_timer = current_time
                    
                    # Get lookahead point for pure pursuit
                    lookahead_x, lookahead_y = planner.get_lookahead_point(robot_x, robot_y)
                    
                    # Navigate to lookahead point
                    left_vel, right_vel, arrived, angle_err = controller.navigate_to(
                        robot_x, robot_y, robot_theta, lookahead_x, lookahead_y
                    )
                    
                    controller.set_velocities(left_vel, right_vel)
                    
                    # Check actual arrival at waypoint
                    dist_to_wp = np.sqrt((target_x - robot_x)**2 + (target_y - robot_y)**2)
                    if dist_to_wp < Config.STOP_DISTANCE:
                        Logger.log("NAV", f"✓ Reached waypoint {current_wp}", "SUCCESS")
                        current_wp += 1
                        
                        if current_wp >= waypoint_mgr.count():
                            Logger.log("NAV", "All waypoints reached!", "SUCCESS")
                            mode[0] = "EDIT"
    waypoints, sel_idx, is_dragging = [], -1, False
    mode, course, stanley = "EDIT", None, None

    win = "CAD Waypoint Navigator"
    cv2.namedWindow(win)
    cv2.createTrackbar("X Offset", win, 200, 400, lambda x: None)
    cv2.createTrackbar("Y Offset", win, 200, 400, lambda x: None)
    cv2.createTrackbar("Heading", win, 180, 360, lambda x: None)

    def mouse_event(event, x, y, flags, param):
        nonlocal waypoints, sel_idx, is_dragging, course
        wx, wy = CoordTransform.screen_to_world(x, y)
        if event == cv2.EVENT_LBUTTONDOWN:
            for i, p in enumerate(waypoints):
                sx, sy = CoordTransform.world_to_screen(p[0], p[1])
                if math.hypot(sx-x, sy-y) < 15:
                    sel_idx, is_dragging = i, True
                    return
            if mode == "EDIT":
                waypoints.append([wx, wy])
                sel_idx, course = len(waypoints)-1, None
        elif event == cv2.EVENT_MOUSEMOVE and is_dragging:
            waypoints[sel_idx] = [wx, wy]
            course = None
        elif event == cv2.EVENT_LBUTTONUP:
            is_dragging = False

    cv2.setMouseCallback(win, mouse_event)

    while robot.step(ts) != -1:
        if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1: break

        ox = (cv2.getTrackbarPos("X Offset", win) - 200) / 10.0 # Decimals
        oy = (cv2.getTrackbarPos("Y Offset", win) - 200) / 10.0
        ot = cv2.getTrackbarPos("Heading", win) - 180
        
        fx, fy, ft, fv = ctrl.update_odometry(ox, oy, ot)
        curr_state_obj = RobotState(fx, fy, ft, fv)

        if mode == "NAVIGATE" and len(waypoints) >= 2:
            if course is None and COMPONENTS_LOADED:
                try:
                    # Filter for spline stability
                    valid_pts = [waypoints[0]]
                    for i in range(1, len(waypoints)):
                        dist = math.hypot(waypoints[i][0]-valid_pts[-1][0], waypoints[i][1]-valid_pts[-1][1])
                        if dist >= Config.MIN_DIST_BETWEEN_POINTS:
                            valid_pts.append(waypoints[i])
                    
                    if len(valid_pts) >= 2:
                        w_x = [p[0] for p in valid_pts]
                        w_y = [p[1] for p in valid_pts]
                        course = CubicSplineCourse(w_x, w_y, target_speed_kmph=5.0)
                        stanley = StanleyController(ctrl.spec, course)
                    else:
                        mode = "EDIT"
                except Exception as e:
                    print(f"Spline Failure: {e}")
                    mode = "EDIT"

            if stanley:
                try:
                    stanley.update(curr_state_obj, ts/1000.0)
                    steer = stanley.get_target_steer_rad()
                    target_v = course.point_speed_mps(stanley.target_course_index)
                    ctrl.set_actuators(steer, target_v)
                except Exception as e:
                    ctrl.set_actuators(0, 0)
        else:
            ctrl.set_actuators(0, 0)

        # Rendering
        canvas = np.zeros((Config.WINDOW_HEIGHT, Config.WINDOW_WIDTH, 3), dtype=np.uint8)
        canvas[:] = Config.COLOR_BG
        
        # Grid (Relative to center)
        for i in range(-10, 11):
            # Vertical lines
            v_x, _ = CoordTransform.world_to_screen(i, 0)
            cv2.line(canvas, (v_x, 0), (v_x, 500), Config.COLOR_GRID, 1)
            # Horizontal lines
            _, h_y = CoordTransform.world_to_screen(0, i)
            cv2.line(canvas, (0, h_y), (900, h_y), Config.COLOR_GRID, 1)

        if course:
            pts = [CoordTransform.world_to_screen(px, py) for px, py in zip(course.x_array, course.y_array)]
            if len(pts) > 1: cv2.polylines(canvas, [np.array(pts)], False, (180, 0, 180), 2)

        for i, p in enumerate(waypoints):
            sx, sy = CoordTransform.world_to_screen(p[0], p[1])
            color = (0, 255, 255) if i == sel_idx else (100, 100, 0)
            cv2.circle(canvas, (sx, sy), 6, color, -1)

        # Draw Robot Marker
        rx, ry = CoordTransform.world_to_screen(fx, fy)
        cv2.circle(canvas, (rx, ry), 12, (0, 255, 0), 2)
        # Vector line for heading
        cv2.line(canvas, (rx, ry), (int(rx + 25*math.cos(ft)), int(ry - 25*math.sin(ft))), (0, 255, 255), 2)
        
        cv2.putText(canvas, f"MODE: {mode} | Pose: {fx:.2f}, {fy:.2f}", (15, 30), 1, 1.2, (255,255,255), 1)
        cv2.imshow(win, canvas)
        
        key = cv2.waitKey(1)
        if key == 32: # Space
            mode = "NAVIGATE" if mode == "EDIT" else "EDIT"
            if mode == "NAVIGATE": course = None 
        elif key == ord('c'):
            waypoints = []; course = None; mode = "EDIT"
        elif key == 27: break

    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()