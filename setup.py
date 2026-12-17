from glob import glob

from setuptools import find_packages, setup

package_name = "deformable_tracker_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Thin ROS 2 wrapper around surpass_vision_track's click-to-track pipeline.",
    entry_points={
        "console_scripts": [
            "target_track_node = deformable_tracker_ros.target_track_node:main",
            "robot_target_node = deformable_tracker_ros.robot_target_node:main",
        ],
    },
)
