"""The config overrides every process of the ROS stack shares (hardware host and brain must see the same config). No ROS import."""


def ros_overrides(source, clean=False):
    """source: sim | webots | hw. The ROS runs keep their own memory folder so they never touch the saved pose / map of main_real.py."""
    ov = {"dashboard": {"enabled": False}, "telemetry": {"enabled": False},
          # the brain is fed in real time: tag detection must not run inside the control tick (simulators default to inline)
          "runtime": {"vision_worker": "thread"},
          "memory": {"dir": f"data_ros/{source}"}}
    if source in ("sim", "webots"):
        ov["memory"].update(autosave=False, load_map=False, use_saved_layout=False)
        ov["depth"] = {"enabled": True}      # like the real rover (RealSense): depth obstacles, and /depth/points for STVL
    if clean:
        ov["sim"] = {"obstacles": [], "craters": []}
    return ov
