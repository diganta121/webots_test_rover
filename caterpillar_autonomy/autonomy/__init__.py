"""Caterpillar autonomy stack: one shared core, adapters for Webots and the real rover."""
import os
import sys


def _own_packages(env=os.environ, platform=sys.platform):
    """Linux: use the packages of `rover.sh fix-opencv` in every program, not only in what rover.sh starts. Ubuntu's own OpenCV 4.6 ends this stack with a
    bare 'Segmentation fault' (cv2.aruco), so the tests, tools and main_*.py crashed when started with plain python3 (2026-12-25). Returns the folder or None."""
    if not platform.startswith("linux") or "cv2" in sys.modules:
        return None
    d = env.get("CATERPILLAR_PYLIB") or os.path.expanduser("~/.local/share/caterpillar-pylib")
    if not any(os.path.isdir(os.path.join(d, m)) for m in ("cv2", "pyrealsense2")):       # (a Jetson keeps its own OpenCV: then only the camera is in there)
        return None
    if d not in sys.path:
        sys.path.insert(0, d)
    return d


_own_packages()
