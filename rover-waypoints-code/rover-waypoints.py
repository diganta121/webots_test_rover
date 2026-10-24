import cv2
import numpy as np
import json
import os
import time
import math
import serial
import serial.tools.list_ports

# Use Try/Except for Webots import so the script runs on a laptop without Webots installed
try:
    from controller import Robot
except ImportError:
    Robot = None

# ============================================================================
# CONFIGURATION
# ============================================================================
class Config:
    DEBUG_MODE = True
    DEBUG_INTERVAL = 0.3 #s
    
    # --- HARDWARE TOGGLES ---
    USE_PHYSICAL = True        # Set to False for Webots, True for Physical Bot
    ENABLE_SLIP_CHECK = True    # Toggle slip detection logic
    BAUD_RATE = 115200

    # --- ARENA & DISPLAY ---
    FLIP_X = False
    FLIP_Y = True
    X_OFFSET_PX = -400 #px
    Y_OFFSET_PX = -200 #px
    ARENA_WIDTH = 9.0 #m
    ARENA_HEIGHT = 5.0 #m
    WINDOW_WIDTH = 1000 #px
    WINDOW_HEIGHT = 700 #px
    SCALE = 100
    
    # --- STARTING POSITION ---
    # These will be set via input at startup
    START_X = 0.0 
    START_Y = 0.0
    
    # --- ROBOT PHYSICAL SPECS ---
    WHEEL_RADIUS = 0.1 #m
    AXLE_LENGTH = 0.4  #m dist btw left and right wheels

    # --- NAVIGATION SETTINGS ---
    ARRIVAL_DISTANCE = 0.2 #m
    MAX_SPEED = 5.0 #m/s
    MIN_SPEED = 0.2 #m/s
    TURN_THRESHOLD = 0.4 #radians
    SLIP_THRESHOLD = 0.15 # Radians difference to trigger slip warning

    # --- VISUALS ---
    COLOR_BG = (20, 20, 20)
    COLOR_GRID = (40, 40, 40)
    COLOR_ROBOT = (0, 255, 0)
    COLOR_WAYPOINT = (255, 255, 0)
    COLOR_CURRENT_WP = (0, 255, 255)
    COLOR_TRAIL = (0, 150, 0)

WAYPOINT_FILE = "waypoints.json"

# ============================================================================
# HARDWARE ABSTRACTION LAYER (HAL)
# ============================================================================
class RobotHAL:
    def __init__(self):
        self.controllers = {"MOTOR": None, "ENC": None, "ACT": None}
        # PERSISTENT STATE
        self.last_heading = 0.0
        self.last_dist_l = 0.0
        self.last_dist_r = 0.0
        self.is_busy = False
        self.action_start_time = 0
        self.ACTION_TIMEOUT = 10.0
        self.sync_ports()

    def sync_ports(self):
        print("\n" + "="*40 + "\n[HAL] INITIATING HANDSHAKE DISCOVERY\n" + "="*40)
        ports = serial.tools.list_ports.comports()

        for p in ports:
            try:
                # Use a slightly longer timeout for discovery (2s)
                ser = serial.Serial(p.device, Config.BAUD_RATE, timeout=2)
                
                # 1. Wait for MCU to finish its "Boot Junk" output
                time.sleep(2.0) 

                # 2. CLEAR BUFFERS: Dump all that 'ets Jul 29' text
                ser.reset_input_buffer()
                ser.reset_output_buffer()

                # 3. Write IDENT? (Explicitly encoded to bytes)
                ser.write("IDENT?\n".encode('ascii'))
                
                # 4. Read multiple lines (In case there's lingering boot text)
                found = False
                for _ in range(10): 
                    line = ser.readline().decode(errors='ignore').strip()
                    if not line: continue
                    
                    print(f"[HAL] Checking {p.device}: Received '{line}'")
                    
                    if line.startswith("ID:"):
                        dev_id = line.split(":")[1]
                        if dev_id in self.controllers:
                            ser.timeout = 0.01 # Set back to fast polling
                            self.controllers[dev_id] = ser
                            print(f"[HAL] SUCCESS: Linked {dev_id} to {p.device}")
                            found = True
                            break
                
                if not found:
                    ser.close()

            except Exception as e:
                print(f"[HAL] Skipping {p.device}: {e}")

        for k, v in self.controllers.items():
            if v is None: print(f"[HAL] !!! WARNING: {k} controller NOT FOUND")

    def send_drive(self, l_vel, r_vel):
        if self.controllers["MOTOR"]:
            # Map the float velocity (e.g., 0 to 5.0) to PWM range (0 to 255)
            # Scaling factor: 255 / Config.MAX_SPEED
            scale = 255.0 / Config.MAX_SPEED
            
            pwm_l = int(np.clip(l_vel * scale, -255, 255))
            pwm_r = int(np.clip(r_vel * scale, -255, 255))
            
            # Format: "M,left_pwm,right_pwm\n" (e.g., "M,-200,150")
            cmd = f"M,{pwm_l},{pwm_r}\n"
            self.controllers["MOTOR"].write(cmd.encode())

    def get_sensors(self):
        # 1. Read Heading & RC Actions (from Arduino)
        if self.controllers["MOTOR"] and self.controllers["MOTOR"].in_waiting:
            line = self.controllers["MOTOR"].readline().decode(errors='ignore').strip()
            if line.startswith("H:"):
                try: self.last_heading = float(line.split(":")[1].split(",")[0])
                except: pass
            elif line.startswith("ACTION:"):
                action = line.split(":")[1]
                self.execute_action(action) # This is now non-blocking
        
        # 2. Read Encoders (from ESP32)
        if self.controllers["ENC"] and self.controllers["ENC"].in_waiting:
            line = self.controllers["ENC"].readline().decode(errors='ignore').strip()
            if line.startswith("D:"):
                try:
                    parts = line.replace("D:", "").split(",")
                    self.last_dist_l, self.last_dist_r = float(parts[0]), float(parts[1])
                except: pass

        # --- ADD THIS: Check if the Action Controller finished its task ---
        if self.is_busy and self.controllers["ACT"] and self.controllers["ACT"].in_waiting:
            resp = self.controllers["ACT"].readline().decode(errors='ignore').strip()
            if "complete" in resp:
                print("[HAL] Action Complete. Releasing Lock.")
                self.is_busy = False # This unlocks the robot
        
        if self.is_busy and (time.time() - self.action_start_time > self.ACTION_TIMEOUT):
            print("[HAL] WARNING: Action timed out. Forcing unlock.")
            self.is_busy = False
        return self.last_heading, self.last_dist_l, self.last_dist_r

    def execute_action(self, cmd):
        """Sends the command and sets the busy flag immediately."""
        if cmd not in ["excavate", "dump"]:
            print(f"[HAL] ERROR: Unknown action command '{cmd}'")
            return
        
        if self.controllers["ACT"] and not self.is_busy:
            self.controllers["ACT"].write(f"{cmd}\n".encode())
            self.is_busy = True
            self.action_start_time = time.time()
        elif self.is_busy:
            print(f"[HAL] Busy: Ignoring command {cmd}")

# ============================================================================
# WAYPOINT & DISPLAY MANAGERS
# ============================================================================
class WaypointManager:
    def __init__(self):
        self.waypoints = []
        self.load_waypoints()
    
    def add_waypoint(self, x, y, cmd=""):
        # Added 'cmd' field for function triggers (excavate, dig, etc.)
        self.waypoints.append({"x": x, "y": y, "cmd": cmd})
        self.save_waypoints()
    
    def clear_waypoints(self):
        self.waypoints = []
        self.save_waypoints()
    
    def save_waypoints(self):
        try:
            with open(WAYPOINT_FILE, 'w') as f:
                json.dump(self.waypoints, f, indent=2)
        except Exception: pass
    
    def load_waypoints(self):
        if os.path.exists(WAYPOINT_FILE):
            try:
                with open(WAYPOINT_FILE, 'r') as f:
                    self.waypoints = json.load(f)
            except Exception: self.waypoints = []
    
    def get_waypoint(self, index):
        if 0 <= index < len(self.waypoints):
            wp = self.waypoints[index]
            # Returns X, Y, and the Command string
            return wp["x"], wp["y"], wp.get("cmd", "")
        return None
    
    def count(self): return len(self.waypoints)

class DisplayManager:
    def __init__(self):
        self.window_name = "Physical Bot Control - Sandy Terrain"
        
    def world_to_screen(self, world_x, world_y):
        tx = world_x * (-1 if Config.FLIP_X else 1)
        ty = world_y * (-1 if Config.FLIP_Y else 1)
        screen_x = int((tx + Config.ARENA_WIDTH/2) * Config.SCALE) + Config.X_OFFSET_PX
        screen_y = int(Config.WINDOW_HEIGHT - (ty + Config.ARENA_HEIGHT/2) * Config.SCALE)
        return screen_x, screen_y
    
    def screen_to_world(self, screen_x, screen_y):
        adj_screen_x = screen_x - Config.X_OFFSET_PX
        world_x = (adj_screen_x / Config.SCALE) - Config.ARENA_WIDTH/2
        world_y = ((Config.WINDOW_HEIGHT - screen_y) / Config.SCALE) - Config.ARENA_HEIGHT/2
        world_x *= (-1 if Config.FLIP_X else 1)
        world_y *= (-1 if Config.FLIP_Y else 1)
        return world_x, world_y
    
    def mouse_callback(self, event, x, y, flags, param):
        waypoint_mgr, mode = param
        if event == cv2.EVENT_LBUTTONDOWN and mode[0] == "EDIT":
            wx, wy = self.screen_to_world(x, y)
            # Default empty command string on click
            waypoint_mgr.add_waypoint(wx, wy, cmd="")

    def draw(self, rx, ry, rt, waypoint_mgr, current_wp_idx, mode, trail, is_slipping):
        canvas = np.zeros((Config.WINDOW_HEIGHT, Config.WINDOW_WIDTH, 3), dtype=np.uint8)
        canvas[:] = Config.COLOR_BG
        
        # Draw Grid
        for i in range(-5, 6):
            sx, _ = self.world_to_screen(i, 0)
            if 0 <= sx < Config.WINDOW_WIDTH: 
                cv2.line(canvas, (sx, 0), (sx, Config.WINDOW_HEIGHT), Config.COLOR_GRID, 1)

        # Draw Trail
        if len(trail) > 1:
            for i in range(len(trail)-1):
                cv2.line(canvas, self.world_to_screen(*trail[i]), self.world_to_screen(*trail[i+1]), Config.COLOR_TRAIL, 1)

        # Draw Waypoints with CAD Labels
        for i in range(waypoint_mgr.count()):
            wx, wy, wcmd = waypoint_mgr.get_waypoint(i)
            color = Config.COLOR_CURRENT_WP if i == current_wp_idx else Config.COLOR_WAYPOINT
            pos = self.world_to_screen(wx, wy)
            
            # Draw the point
            cv2.circle(canvas, pos, 6, color, -1)
            
            # CAD Style Labels: Number + Coords
            cad_label = f"{i}: [{wx:.2f}, {wy:.2f}]"
            if wcmd: cad_label += f" ({wcmd})" # Show command if exists
            
            cv2.putText(canvas, cad_label, (pos[0] + 10, pos[1] - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1, cv2.LINE_AA)

        # Draw Robot
        r_pos = self.world_to_screen(rx, ry)
        cv2.circle(canvas, r_pos, 12, Config.COLOR_ROBOT, -1)
        visual_theta = rt
        if Config.FLIP_X: visual_theta = np.pi - visual_theta
        if Config.FLIP_Y: visual_theta = -visual_theta
        arrow_end = (int(r_pos[0] + 25 * np.cos(visual_theta)), int(r_pos[1] - 25 * np.sin(visual_theta)))
        cv2.arrowedLine(canvas, r_pos, arrow_end, (255, 255, 255), 2)
        
        # HUD
        status = f"MODE: {mode[0]} | WP: {current_wp_idx} | SLIP_CHECK: {'ON' if Config.ENABLE_SLIP_CHECK else 'OFF'}"
        cv2.putText(canvas, status, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
        if is_slipping and Config.ENABLE_SLIP_CHECK:
            cv2.putText(canvas, "!!! SLIP DETECTED !!!", (Config.WINDOW_WIDTH//2 - 100, 50), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255), 2)
        
        cv2.imshow(self.window_name, canvas)

# ============================================================================
# CONTROLLER LOGIC
# ============================================================================
class RobotController:
    def __init__(self, robot, timestep):
        self.robot = robot
        self.last_left = 0
        self.last_right = 0
        self.last_rt = 0
        self.initialized = False
        
        if robot: # Webots Setup
            self.motors = [robot.getDevice(n) for n in ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]]
            for m in self.motors:
                m.setPosition(float('inf'))
                m.setVelocity(0.0)
            self.left_enc = robot.getDevice("front left wheel motor sensor")
            self.right_enc = robot.getDevice("front right wheel motor sensor")
            self.left_enc.enable(timestep)
            self.right_enc.enable(timestep)
            self.imu = robot.getDevice("imu compass")
            self.imu.enable(timestep)
            self.heading_offset = 0.0
            robot.step(timestep)
            self.sync_sensors()

    def sync_sensors(self):
        if self.robot:
            self.last_left = self.left_enc.getValue()
            self.last_right = self.right_enc.getValue()
            h = self.imu.getValues()
            self.heading_offset = np.arctan2(h[1], h[0])

    def update_odometry(self, rx, ry, rt):
        # Original Webots Odometry
        cl, cr = self.left_enc.getValue(), self.right_enc.getValue()
        h = self.imu.getValues()
        raw_bearing = np.arctan2(h[1], h[0])
        rt = ((raw_bearing - self.heading_offset) + np.pi) % (2 * np.pi) - np.pi
        
        dl = (cl - self.last_left) * Config.WHEEL_RADIUS
        dr = (cr - self.last_right) * Config.WHEEL_RADIUS
        dist = (dl + dr) / 2.0
        rx += dist * np.cos(rt); ry += dist * np.sin(rt)
        self.last_left, self.last_right = cl, cr
        return rx, ry, rt

    def update_physical_odometry(self, rx, ry, rt, new_h, dist_l_cm, dist_r_cm):
        cur_l = dist_l_cm / 100.0
        cur_r = dist_r_cm / 100.0
        
        # ZEROING LOGIC: On first run, set "last" to "current" so delta is 0
        if not self.initialized:
            self.last_left = cur_l
            self.last_right = cur_r
            self.last_rt = new_h
            self.initialized = True
            return rx, ry, rt, False
        
        # 1. Delta Distances
        dl = cur_l - self.last_left
        dr = cur_r - self.last_right
        
        # 2. Slip Detection Logic
        # Calculate how much we SHOULD have rotated based on wheels
        expected_dtheta = (dr - dl) / Config.AXLE_LENGTH
        # Calculate how much we ACTUALLY rotated based on IMU
        actual_dtheta = new_h - self.last_rt
        while actual_dtheta > np.pi: actual_dtheta -= 2*np.pi
        while actual_dtheta < -np.pi: actual_dtheta += 2*np.pi
        
        slip_flag = abs(expected_dtheta - actual_dtheta) > Config.SLIP_THRESHOLD
        
        # 3. Position Update (Trust IMU for heading, Encoders for distance)
        avg_dist = (dl + dr) / 2.0
        rt = new_h
        rx += avg_dist * np.cos(rt)
        ry += avg_dist * np.sin(rt)
        
        self.last_left, self.last_right, self.last_rt = cur_l, cur_r, rt
        return rx, ry, rt, slip_flag
        
    def set_velocities(self, l, r):
        l, r = np.clip([l, r], -10.0, 10.0)
        for i, m in enumerate(self.motors):
            m.setVelocity(l if i % 2 == 0 else r)
            
    def navigate_to(self, rx, ry, rt, tx, ty, *args):
        dx, dy = tx - rx, ty - ry
        dist = np.sqrt(dx**2 + dy**2)
        if dist < Config.ARRIVAL_DISTANCE: return 0.0, 0.0, True, 0.0
        
        target_angle = np.arctan2(dy, dx)
        err = target_angle - rt
        while err > np.pi: err -= 2*np.pi
        while err < -np.pi: err += 2*np.pi
        
        if abs(err) > Config.TURN_THRESHOLD:
            spd = 3.0 * np.sign(err) 
            return spd, -spd, False, err
        
        base = Config.MIN_SPEED + (Config.MAX_SPEED - Config.MIN_SPEED) * (1.0 - abs(err)/Config.TURN_THRESHOLD)
        steer = 4.0 * err
        return base + steer, base - steer, False, err

# ============================================================================
# MAIN
# ============================================================================
def main():
    # Initialize hardware or simulation
    if Config.USE_PHYSICAL:
        hal = RobotHAL()
        robot = None
        ts = 50 # 50ms loop
    else:
        hal = None
        robot = Robot()
        if not robot: return # Safety check
        ts = int(robot.getBasicTimeStep())

    controller = RobotController(robot, ts)
    waypoint_mgr = WaypointManager()
    display_mgr = DisplayManager()

    rx, ry, rt = 0.0, 0.0, 0.0
    current_wp_idx, mode, trail = 0, ["EDIT"], []
    last_debug = 0
    is_slipping = False

    cv2.namedWindow(display_mgr.window_name)
    cv2.setMouseCallback(display_mgr.window_name, display_mgr.mouse_callback, (waypoint_mgr, mode))

    print(f"\n[SYSTEM] Started in {'PHYSICAL' if Config.USE_PHYSICAL else 'SIMULATION'} mode.")

    while True:
        # Tick Timing
        if Config.USE_PHYSICAL:
            time.sleep(ts/1000.0)
            cur_h, cur_l, cur_r = hal.get_sensors()
            # Update position every tick
            rx, ry, rt, is_slipping = controller.update_physical_odometry(rx, ry, rt, cur_h, cur_l, cur_r)
        else:
            if robot.step(ts) == -1: break
            rx, ry, rt = controller.update_odometry(rx, ry, rt)

        # Update Path Trail
        if not trail or np.linalg.norm(np.array([rx, ry]) - np.array(trail[-1])) > 0.05:
            trail.append((rx, ry))
        
        is_hardware_locked = True if (Config.USE_PHYSICAL and hal.is_busy) else False
        
        
        # Navigation logic
        l_v, r_v, a_err = 0, 0, 0

        if is_hardware_locked:
            # STOP EVERYTHING while hardware is digging/dumping
            l_v, r_v = 0.0, 0.0
            if Config.USE_PHYSICAL: hal.send_drive(0, 0)
        
        elif mode[0] == "NAVIGATE" and current_wp_idx < waypoint_mgr.count():
            # 1. Manually unpack the 3 values (x, y, and the command string)
            tx, ty, target_cmd = waypoint_mgr.get_waypoint(current_wp_idx)
            
            # 2. Pass only the x and y to the navigator
            l_v, r_v, arrived, a_err = controller.navigate_to(rx, ry, rt, tx, ty)
             
            if Config.USE_PHYSICAL: hal.send_drive(l_v, r_v)
            else: controller.set_velocities(l_v, r_v)

            if arrived: 
                # 3. If a command exists (e.g., "excavate"), trigger it via HAL
                if target_cmd and Config.USE_PHYSICAL:
                    print(f"[SYSTEM] Executing Waypoint Command: {target_cmd}")
                    hal.execute_action(target_cmd)
                
                current_wp_idx += 1
                if current_wp_idx >= waypoint_mgr.count():
                    mode[0] = "EDIT"
                    if Config.USE_PHYSICAL: hal.send_drive(0, 0)
                    else: controller.set_velocities(0, 0)
        else:
            # Idle/Edit mode
            if Config.USE_PHYSICAL: hal.send_drive(0, 0)
            else: controller.set_velocities(0, 0)

        # Debug & Display
        if Config.DEBUG_MODE and (time.time() - last_debug) > Config.DEBUG_INTERVAL:
            print(f"[{mode[0]}] Pos:({rx:.2f},{ry:.2f}) H:{np.degrees(rt):.1f}° Slip:{is_slipping}")
            last_debug = time.time()

        display_mgr.draw(rx, ry, rt, waypoint_mgr, current_wp_idx, mode, trail, is_slipping)
        
        # Input Handling
        k = cv2.waitKey(1) & 0xFF
        if k == 27: break # ESC
        elif k == ord(' '): 
            mode[0] = "NAVIGATE" if mode[0] == "EDIT" else "EDIT"
            current_wp_idx = 0
        elif k == ord('c'): waypoint_mgr.clear_waypoints()
        elif k == ord('r'):
            rx, ry, rt = 0.0, 0.0, 0.0
            trail.clear()
            controller.sync_sensors()
        elif k == ord('t') and Config.USE_PHYSICAL: hal.sync_ports()
        elif k == ord('s'): Config.ENABLE_SLIP_CHECK = not Config.ENABLE_SLIP_CHECK
        elif k == ord('e') and Config.USE_PHYSICAL: hal.execute_action("excavate")
        elif k == ord('d') and Config.USE_PHYSICAL: hal.execute_action("dump")

    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()