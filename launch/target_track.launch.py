"""Launch the deformable target tracker node from the deform_cv venv (it needs
fast_tissue_rec + surpass_vision_track, which the system Python does not have).

    ros2 launch deformable_tracker_ros target_track.launch.py show:=true
"""
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

_CALIB = "/home/silvia/surpass_ws/stereo_calibration.json"
_PYTHON = "/home/silvia/deformation_code/deform_cv/bin/python"


def _node(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in
           ("python", "camera_name", "calibration", "out_root", "show", "extra")}
    out = os.path.join(os.path.expanduser(cfg["out_root"]), time.strftime("%y-%m-%d_%H%M%S"))
    cmd = [cfg["python"], "-m", "deformable_tracker_ros.target_track_node",
           "--camera-name", cfg["camera_name"], "--calibration", cfg["calibration"],
           "--seed", "akaze", "--seed-bbox", "420", "0", "1500", "1080",
           "--ncc-kill", "0.50", "--resample-min-tracks", "40",
           "--seed-specularity-filter", "235", "--seed-specularity-dilate", "31",
           "--max-corners", "2000", "--min-distance", "18",
           "--kernel", "gaussian", "--sigma-mm", "5", "--smoothing", "1e-2", "--n-centers", "120",
           "--add-every", "30", "--add-grid", "8", "6",
           "--add-min-per-cell", "2", "--add-max-new-per-cell", "5",
           "--ref-min-age", "4", "--ref-max-age", "20", "--ref-corr-floor", "20",
           "--color-tracks-by", "rbf_status",
           "--out", out]
    if cfg["show"].lower() in ("1", "true", "yes"):
        cmd.append("--show")
    cmd += cfg["extra"].split()
    return [ExecuteProcess(cmd=cmd, output="screen", sigterm_timeout="15")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("python", default_value=_PYTHON),
        DeclareLaunchArgument("camera_name", default_value="camera"),
        DeclareLaunchArgument("calibration", default_value=_CALIB),
        DeclareLaunchArgument("out_root", default_value="~/deformable_runs"),
        DeclareLaunchArgument("show", default_value="true"),
        DeclareLaunchArgument("extra", default_value="",
                              description="extra CLI flags passed to the node"),
        OpaqueFunction(function=_node),
    ])
