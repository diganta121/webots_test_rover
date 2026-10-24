import cv2
import numpy as np
import json
import os
import sys
import time
import math
from pathlib import Path
from controller import Robot

# ============================================================================
# 1. PATH SETTING & ROBUST IMPORTS
# ============================================================================
abs_dir_path = str(Path(__file__).absolute().parent)
# This path needs to point to the folder CONTAINING the 'components' folder
print(abs_dir_path)
from pathlib import Path
import sys

CONTROLLER_DIR = Path(__file__).resolve().parent
SIM_DIR = CONTROLLER_DIR.parents[1]

sys.path.insert(0, str(SIM_DIR))

print("Controller directory:", CONTROLLER_DIR)
print("Simulation directory:", SIM_DIR)
print("Components directory:", SIM_DIR / "components")
print("Components exists:", (SIM_DIR / "components").is_dir())
# Fallback definitions in case imports fail
class VehicleSpecification:
    def __init__(self):
        self.wheel_base_m = 0.3
        self.color = 'r'

class SensorParameters:
    def __init__(self, lon_m=0, max_m=15, dist_std_rate=0.05):
        self.lon_m = lon_m
        self.max_m = max_m
        self.dist_std_rate = dist_std_rate

# Try to import the advanced components
try:
    from components.course.cubic_spline_course.cubic_spline_course import CubicSplineCourse
    from components.control.pure_pursuit.pure_pursuit_controller import PurePursuitController
    from components.mapping.ndt.ndt_global_mapper import NdtGlobalMapper
    # Re-assign if imports work
    from components.sensors.sensor_parameters import SensorParameters
    from components.vehicle.vehicle_specification import VehicleSpecification
    COMPONENTS_LOADED = True
except ImportError:
    print("WARNING: Shisato Yano components not found. Mapping/Splines disabled.")
    COMPONENTS_LOADED = False

# ============================================================================
# 2. CONFIGURATION
# ============================================================================
class Config:
    WHEEL_RADIUS = 0.04 # ROSbot wheels are smaller (~4cm)
    ARENA_WIDTH, ARENA_HEIGHT = 9.0, 5.0
    WINDOW_WIDTH, WINDOW_HEIGHT = 900, 500
    SCALE = 100  
    LIDAR_MAX_RANGE = 12.0
    COLOR_BG = (20, 20, 20)
    COLOR_ROBOT = (0, 255, 0)
    COLOR_NDT = (100, 100, 255)

# ============================================================================
# 3. ROBOT CONTROLLER
# ============================================================================
class RobotController:
    def __init__(self, robot, timestep):
        self.robot = robot
        # 4-wheel drive motors for ROSbot
        motor_names = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
        self.motors = []
        for name in motor_names:
            m = robot.getDevice(name)
            if m:
                m.setPosition(float('inf'))
                m.setVelocity(0.0)
                self.motors.append(m)
        
        # Lidar initialization with name fallback
        self.lidar = None
        for name in ["laser", "Lidar", "lidar", "rplidar"]:
            dev = robot.getDevice(name)
            if dev:
                self.lidar = dev
                self.lidar.enable(timestep)
                self.lidar.enablePointCloud()
                print(f"SUCCESS: Lidar found as '{name}'")
                break
        
        if not self.lidar:
            print("ERROR: No Lidar device found. Check Webots Scene Tree names.")

        self.imu = robot.getDevice("imu compass")
        if self.imu: self.imu.enable(timestep)
        
        # Encoders (ROSbot standard names)
        self.left_enc = robot.getDevice("front left wheel motor sensor")
        self.right_enc = robot.getDevice("front right wheel motor sensor")
        if self.left_enc: self.left_enc.enable(timestep)
        if self.right_enc: self.right_enc.enable(timestep)

        # Setup Mapping
        self.spec = VehicleSpecification()
        self.sensor_params = SensorParameters(lon_m=0.1, max_m=Config.LIDAR_MAX_RANGE)
        
        if COMPONENTS_LOADED:
            self.mapper = NdtGlobalMapper(sensor_params=self.sensor_params, center_x_m=0.0, center_y_m=0.0)
        else:
            self.mapper = None

        self.last_left, self.last_right = 0, 0

    def get_lidar_points(self):
        if not self.lidar: return np.array([])
        range_image = self.lidar.getRangeImage()
        res = self.lidar.getHorizontalResolution()
        fov = self.lidar.getFov()
        points = []
        for i, dist in enumerate(range_image):
            if 0.1 < dist < Config.LIDAR_MAX_RANGE:
                # ROSbot Lidar usually rotates clockwise
                angle = (fov / 2.0) - (i * (fov / res))
                points.append([dist * math.cos(angle), dist * math.sin(angle)])
        return np.array(points).T

    def update_odometry(self, rx, ry, rt):
        if not self.left_enc or not self.right_enc: return rx, ry, rt
        cl, cr = self.left_enc.getValue(), self.right_enc.getValue()
        if np.isnan(cl) or np.isnan(cr): return rx, ry, rt
        
        # Heading from IMU
        if self.imu:
            h = self.imu.getValues()
            rt = np.arctan2(h[1], h[0]) 
        
        # Displacement
        dist = ((cl - self.last_left) + (cr - self.last_right)) * Config.WHEEL_RADIUS / 2.0
        rx += dist * np.cos(rt)
        ry += dist * np.sin(rt)
        
        self.last_left, self.last_right = cl, cr
        return rx, ry, rt

def main():
    robot = Robot()
    ts = int(robot.getBasicTimeStep())
    controller = RobotController(robot, ts)
    
    rx, ry, rt = 0.0, 0.0, 0.0
    
    while robot.step(ts) != -1:
        # 1. Update Position
        rx, ry, rt = controller.update_odometry(rx, ry, rt)
        
        # 2. Update NDT Map
        points = controller.get_lidar_points()
        if controller.mapper and points.size > 0:
            controller.mapper.update(points, rx, ry, rt)

        # 3. Simple visualization
        canvas = np.zeros((Config.WINDOW_HEIGHT, Config.WINDOW_WIDTH, 3), dtype=np.uint8)
        canvas[:] = Config.COLOR_BG
        
        # Draw Map
        if controller.mapper:
            for grid in controller.mapper.map:
                sx = int((grid.mean[0] + Config.ARENA_WIDTH/2) * Config.SCALE)
                sy = int(Config.WINDOW_HEIGHT - (grid.mean[1] + Config.ARENA_HEIGHT/2) * Config.SCALE)
                if 0 <= sx < Config.WINDOW_WIDTH and 0 <= sy < Config.WINDOW_HEIGHT:
                    cv2.circle(canvas, (sx, sy), 1, Config.COLOR_NDT, -1)

        # Draw Robot
        rsx = int((rx + Config.ARENA_WIDTH/2) * Config.SCALE)
        rsy = int(Config.WINDOW_HEIGHT - (ry + Config.ARENA_HEIGHT/2) * Config.SCALE)
        cv2.circle(canvas, (rsx, rsy), 8, Config.COLOR_ROBOT, -1)
        
        cv2.imshow("NDT Mapping", canvas)
        if cv2.waitKey(1) == 27: break

if __name__ == "__main__":
    main()