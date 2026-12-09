"""Launch the deformable target tracker node from the surpass-phase2 venv (it needs
fast_tissue_rec + surpass_vision_track, which the system Python does not have).

    ros2 launch deformable_tracker_ros target_track.launch.py show:=true
"""
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

_CALIB = ("/home/jbarrag3/research/surpass-phase2/deformable_datasets/global_calibration/"
          "calibration_storz.json")


def _node(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in
           ("python", "camera_name", "calibration", "out_root", "show", "extra")}
    out = os.path.join(os.path.expanduser(cfg["out_root"]), time.strftime("%y-%m-%d_%H%M%S"))
    cmd = [cfg["python"], "-m", "deformable_tracker_ros.target_track_node",
           "--camera-name", cfg["camera_name"], "--calibration", cfg["calibration"],
           "--seed", "akaze", "--seed-bbox", "420", "0", "1500", "1080",
           "--ncc-kill", "0.60", "--resample-min-tracks", "40",
           "--kernel", "gaussian", "--sigma-mm", "5", "--smoothing", "1e-4",
           "--out", out]
    if cfg["show"].lower() in ("1", "true", "yes"):
        cmd.append("--show")
    cmd += cfg["extra"].split()
    return [ExecuteProcess(cmd=cmd, output="screen", sigterm_timeout="15")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("python", default_value="/home/jbarrag3/pyvenv/surpass-phase2/bin/python"),
        DeclareLaunchArgument("camera_name", default_value="camera"),
        DeclareLaunchArgument("calibration", default_value=_CALIB),
        DeclareLaunchArgument("out_root", default_value="~/deformable_runs"),
        DeclareLaunchArgument("show", default_value="true"),
        DeclareLaunchArgument("extra", default_value="",
                              description="extra CLI flags passed to the node"),
        OpaqueFunction(function=_node),
    ])
