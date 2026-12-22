"""The config overrides every process of the ROS stack shares (hardware host and brain must see the same config), and what the web
dashboard may do when it sits inside the brain node. No ROS import."""


def ros_overrides(source, clean=False):
    """source: sim | webots | hw. On the real rover (hw) the memory folder is the normal data/, so the arena layout, tag positions, self
    mask and map set up with main_real.py carry over. Simulator runs keep their own folder and never touch that."""
    ov = {"dashboard": {"enabled": False}, "telemetry": {"enabled": False},      # the brain node switches the dashboard on itself
          # the brain is fed in real time: tag detection must not run inside the control tick (simulators default to inline)
          "runtime": {"vision_worker": "thread"}}
    if source in ("sim", "webots"):
        ov["memory"] = {"dir": f"data_ros/{source}", "autosave": False, "load_map": False, "use_saved_layout": False}
        ov["depth"] = {"enabled": True}      # like the real rover (RealSense): depth obstacles, and /depth/points for STVL
    if clean:
        ov["sim"] = {"obstacles": [], "craters": []}
    return ov


# Self-test steps that only make sense with the serial boards in this process (main_real.py), besides every step that moves the rover.
NEEDS_BOARDS = ("imu_board", "imu_cal")
USE_MAIN_REAL = ("not available while the rover runs under ROS: run `bash scripts/rover.sh calibrate` (main_real.py on this same page; it stops ROS), "
                 "press Save fixes, then start ROS again")


def dashboard_refusal(path, body, step_meta):
    """Real rover under ROS: why this dashboard request must be refused, or None when it may run. The boards and their ports belong to
    the hardware host, so nothing that reconnects them, drives raw PWM or runs a motion routine works from inside the brain; letting
    it start would report simulator results for the real rover."""
    action = (body or {}).get("action")
    if path == "/api/cmd" and (body or {}).get("name") in ("connect", "camera_setup", "sensor"):
        return f"reconnecting devices is {USE_MAIN_REAL}"
    if path == "/api/pattern" and action == "start":
        return f"the pattern test is {USE_MAIN_REAL}"
    if path == "/api/tune" and action == "run":
        return f"the auto-tuner is {USE_MAIN_REAL}"
    if path == "/api/selftest":
        if action == "full" or (action == "run" and (body or {}).get("step", "all") == "all"):
            return f"the full self-test is {USE_MAIN_REAL} (the quick check and single passive steps work here)"
        if action == "run":
            step = str(body.get("step"))
            if step in NEEDS_BOARDS or (step_meta.get(step) or {}).get("mode") == "move":
                return f"self-test step '{step}' is {USE_MAIN_REAL}"
    return None
