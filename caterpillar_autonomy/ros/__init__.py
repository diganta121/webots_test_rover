"""ROS 2 wrapper for the Caterpillar autonomy stack (docs/ROS_GUI_PLAN.md).

Layout:
    messages.py      pure Python: topic names, status -> telemetry mapping, command parsing (no ROS import)
    guard.py         pure Python: E-STOP latch, hands-free lock, link-loss rules, declaration records (no ROS import)
    wrapper_node.py  Jetson side: runs App, publishes telemetry, executes guarded commands (needs rclpy)
    gui.py           laptop side: Tkinter operator window (needs rclpy)
    image_throttle.py  optional: re-publish an external CompressedImage topic at a lower rate (needs rclpy)

Only wrapper_node.py, gui.py and image_throttle.py import rclpy, so everything else is tested on any machine.
"""
