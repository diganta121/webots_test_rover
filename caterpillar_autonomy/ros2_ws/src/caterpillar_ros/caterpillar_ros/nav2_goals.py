"""Pure mission-goal construction helpers shared by the ROS Nav2 mission node and tests."""


def waypoint_goal(cfg, name, current_yaw=0.0):
    """Return the exact saved waypoint position and requested heading (or preserve current heading)."""
    wp = (cfg.get("waypoints") or {}).get(str(name))
    if wp is None:
        raise KeyError(f"unknown waypoint {name!r}")
    yaw = wp.get("yaw")
    if yaw is None:
        yaw = current_yaw
    return str(name), float(wp["x"]), float(wp["y"]), float(yaw)
