"""Webots entry point sharing the hardware-independent navigator and mission manager."""
import sys
from pathlib import Path

import numpy as np
from controller import Robot

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from core.config import load_config
from core.types import DriveCommand
from adapters.webots_io import WebotsRobotIO
from core.navigation import MarkerNavigator
from mission.manager import MissionManager
from vision.apriltag_vision import AprilTagVision


def main():
    cfg = load_config(ROOT / "config" / "robot.yaml")
    robot = Robot()
    io = WebotsRobotIO(robot, cfg)
    wc = cfg["webots"]
    m = cfg["mission"]
    width, height = io.width, io.height
    f = (width / 2.0) / np.tan(io.camera.getFov() / 2.0)
    tag_size = float(wc.get("tag_size_m", m["tag_size_m"]))
    vcfg = m.get("vision", {})
    vision = AprilTagVision(
        m["tag_family"], tag_size, (f, f, width / 2.0, height / 2.0),
        dropout_hold_frames=vcfg.get("dropout_hold_frames", 0),
        fallback_on_miss=vcfg.get("fallback_on_miss", True),
        min_decision_margin=vcfg.get("min_decision_margin", 0.0),
    )
    nav = MarkerNavigator(cfg)
    mission = MissionManager(cfg)
    if m.get("enabled", True):
        mission.start()
    waypoint = mission.waypoint
    if waypoint:
        nav.set_target(waypoint["tag_id"], waypoint.get("standoff_m"), waypoint.get("offset_deg"))

    allow = bool(cfg.get("safety", {}).get("allow_webots_motion", True))
    sim_mechanism_s = float(wc.get("simulate_mechanism_s", 1.5))
    mechanism_until = None
    counter = 0
    print(f"[WEBOTS] ready camera={width}x{height} tag={tag_size:.3f}m allow_motion={allow}")

    try:
        while io.step() != -1:
            frame = io.read_frame()
            if frame.camera_image is None:
                io.write_drive(DriveCommand(reason="no_camera_image"))
                continue

            detections = vision.detect(frame.camera_image)
            if mission.state == "NAVIGATING":
                left, right, status = nav.update(detections, enabled=allow)
                if status["state"] == "ARRIVED":
                    event = mission.on_arrival()
                    io.write_drive(DriveCommand(reason="waypoint_arrived"))
                    if event["kind"] in ("EXCAVATE", "DUMP"):
                        # The world has no verified servo model: simulate a stationary dwell only.
                        mechanism_until = robot.getTime() + sim_mechanism_s
                        mission.state = "SIM_MECHANISM"
                    elif event["kind"] == "ADVANCED":
                        waypoint = mission.waypoint
                        if waypoint:
                            nav.set_target(waypoint["tag_id"], waypoint.get("standoff_m"), waypoint.get("offset_deg"))
                    else:
                        mission.state = "COMPLETE"
                else:
                    io.write_drive(DriveCommand(left, right, "marker_navigation"))
            elif mission.state == "SIM_MECHANISM":
                io.write_drive(DriveCommand(reason="sim_mechanism_dwell"))
                if robot.getTime() >= mechanism_until:
                    mission.on_mechanism_done()
                    waypoint = mission.waypoint
                    if waypoint:
                        nav.set_target(waypoint["tag_id"], waypoint.get("standoff_m"), waypoint.get("offset_deg"))
            else:
                io.write_drive(DriveCommand(reason="mission_idle"))

            if counter % 40 == 0:
                print(
                    "[WEBOTS]", mission.status(), "NAV", nav.status(),
                    "visible=", vision.last_seen_ids,
                    "sensor_health=", frame.health,
                    "imu_yaw=", frame.imu_yaw_rad,
                    "encoder_delta=", frame.encoder_delta_m,
                )
            counter += 1
    finally:
        io.close()


if __name__ == "__main__":
    main()
