"""Webots controller. Uses the ROSbot device names supplied in the user's working sample."""
import sys, time
from pathlib import Path
import numpy as np
from controller import Robot

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from core.config import load_config
from core.navigation import MarkerNavigator
from vision.apriltag_vision import AprilTagVision


def optional_device(robot, name):
    if not name: return None
    try: return robot.getDevice(name)
    except Exception: return None


def main():
    cfg = load_config()
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    wc = cfg['webots']

    camera = optional_device(robot, wc.get('camera_device', 'camera rgb'))
    if camera is None:
        raise RuntimeError('Required Webots camera device not found. Check camera_device in config/robot.yaml')
    camera.enable(timestep)
    width, height = camera.getWidth(), camera.getHeight()
    focal = (width / 2.0) / np.tan(camera.getFov() / 2.0)
    cam_params = (focal, focal, width / 2.0, height / 2.0)

    motors = []
    for name in wc.get('motors', []):
        motor = optional_device(robot, name)
        if motor is None:
            print(f'[HW][MISSING] motor: {name}')
            motors.append(None)
        else:
            motor.setPosition(float('inf'))
            motor.setVelocity(0.0)
            motors.append(motor)
    if len(motors) != 4 or any(m is None for m in motors):
        raise RuntimeError('All four drive motors are required for Webots driving; fix motor device names.')

    encoders = []
    if wc.get('use_encoders', True):
        for name in (wc.get('left_encoder'), wc.get('right_encoder')):
            sensor = optional_device(robot, name)
            if sensor:
                sensor.enable(timestep)
            else:
                print(f'[CAPABILITY][MISSING] encoder: {name}')
            encoders.append(sensor)
    imu = optional_device(robot, wc.get('imu')) if wc.get('use_imu', True) else None
    if imu:
        try: imu.enable(timestep)
        except Exception: imu = None
    if imu is None: print('[CAPABILITY][DEGRADED] IMU unavailable; visual bearing control remains active.')

    m = cfg['mission']
    vision = AprilTagVision(m['tag_family'], m['tag_size_m'], cam_params,
        m['minimum_filter_votes'], m['max_pose_disagreement_m'], m['confirm_frames'])
    nav = MarkerNavigator(cfg)
    max_w = float(wc.get('max_wheel_rad_s', 6.28))
    seq = 0

    def drive(left, right):
        left = float(np.clip(left, -1, 1)) * max_w
        right = float(np.clip(right, -1, 1)) * max_w
        motors[0].setVelocity(left); motors[2].setVelocity(left)
        motors[1].setVelocity(right); motors[3].setVelocity(right)

    print('[BOOT] Caterpillar autonomy Webots controller ready')
    print(f'[CAMERA] {width}x{height}, f={focal:.1f}px, tag_size={m["tag_size_m"]}m')
    while robot.step(timestep) != -1:
        raw = camera.getImage()
        if raw is None:
            drive(0, 0); continue
        frame = np.frombuffer(raw, dtype=np.uint8).reshape((height, width, 4))
        detections = vision.detect(frame)
        left, right, status = nav.update(detections)
        if status.get('state') == 'EXCAVATION_READY':
            print('[SIM] Mechanism ESP not attached to Webots controller; skipping physical excavation sequence.')
            nav.release_excavation_waypoint()
            left, right, status = nav.update(detections)
        if status.get('state') == 'DUMP_READY':
            print('[SIM] Mechanism ESP not attached to Webots controller; skipping physical dump sequence.')
            nav.release_dump_waypoint()
            left, right, status = nav.update(detections)
        drive(left, right)
        if seq % 10 == 0:
            print('[NAV]', status, 'motors=', round(left, 2), round(right, 2),
                  'encoders=', 'available' if len(encoders)==2 and all(encoders) else 'missing')
        seq += 1

if __name__ == '__main__': main()
