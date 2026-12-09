"""Fallback values for the ros_bridge section of config/robot.yaml (that file is the source; these only apply when a key is missing,
e.g. in a bare unit test). Keep in step with robot.yaml."""
RC_DEFAULTS = dict(
    host="127.0.0.1", port=8770, topic_prefix="caterpillar", world_frame="odom", base_frame="base_link", scan_frame="base_link",
    scan_bins=360, lidar_z_m=0.20, publish_map_to_odom=True, grid_free_below=0.0, imu_var_known=0.01, imu_var_unknown=1.0e6,
    odom_var_floor=1.0e-4, yaw_std_rad=0.1, reconnect_s=1.0,
    channels=["hello", "cfg", "state", "scan", "grid", "camera", "depth", "path", "obstacles", "stvl", "terrain"],
    camera_optical_frame="camera_optical", depth_optical_frame="depth_optical",
    diagnostics_hz=2.0, status_text_z_m=0.9, status_text_h_m=0.18, terrain_stride=2, terrain_max_triangles=30000, terrain_h_min_m=-0.15,
    terrain_h_max_m=0.45, obstacle_height_m=0.30, crater_height_m=0.02)
