import glob
import os

from setuptools import find_packages, setup

package_name = "caterpillar_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob.glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob.glob("config/*.yaml") + glob.glob("config/*.xml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="kl mithunvel",
    maintainer_email="klm@smtw.in",
    description="ROS 2 nodes of the Caterpillar rover (device nodes, brain, Nav2 mission, VLM advisor).",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "base_node = caterpillar_ros.base_node:main",
            "lidar_node = caterpillar_ros.lidar_node:main",
            "imu_node = caterpillar_ros.imu_node:main",
            "camera_node = caterpillar_ros.camera_node:main",
            "depth_cloud_node = caterpillar_ros.depth_cloud_node:main",
            "brain_node = caterpillar_ros.brain_node:main",
            "mission_node = caterpillar_ros.mission_node:main",
            "ai_advisor_node = caterpillar_ros.ai_advisor_node:main",
        ],
    },
)
