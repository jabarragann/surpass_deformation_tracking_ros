# deformable_tracker_ros

Thin ROS 2 (Jazzy) wrapper around `online-deformation-target-track` from
[`surpass_vision_track`](../deformable_tracker). All tracking, depth, RBF and GUI code lives
there; this package only adds topics.

## Topics

| Topic | Type | |
|---|---|---|
| `/surpass_robot/stereo_camera/measured_cp` (sub) | `geometry_msgs/PoseStamped` | `T_world<-camera`; latest value used |
| `/deformable_tracker/target/point_camera` (pub) | `geometry_msgs/PointStamped` | target in the camera frame (m), one per depth+RBF update |
| `/deformable_tracker/target/point_world` (pub) | `geometry_msgs/PointStamped` | same point in the robot frame (`world`) |
| `/deformable_tracker/target/set_uv` (sub) | `geometry_msgs/Point` | pick a target: x=u, y=v (full-res pixel) |
| `/deformable_tracker/target/clear` (sub) | `std_msgs/Empty` | clear the target |

Stamps are the capture time of the frame the sample describes.

## Install / run

Runs from the venv that has `fast_tissue_rec` and `surpass_vision_track`:

```bash
/home/silvia/deformation_code/deform_cv/bin/python -m pip install -e .   # once
source /opt/ros/jazzy/setup.zsh   # setup.bash if you use bash

OUT=~/deformable_runs/$(date +%y-%m-%d_%H%M%S)

# live camera, with the mosaic + full-frame click window
/home/silvia/deformation_code/deform_cv/bin/python -m deformable_tracker_ros.target_track_node \
    --camera-name camera \
    --calibration /home/silvia/surpass_ws/stereo_calibration.json \
    --seed akaze --seed-bbox 420 0 1500 1080 --ncc-kill 0.50 --resample-min-tracks 40 \
    --seed-specularity-filter 235 --seed-specularity-dilate 31 \
    --max-corners 2000 --min-distance 18 \
    --kernel gaussian --sigma-mm 5 --smoothing 1e-2 --n-centers 120 \
    --add-every 30 --add-grid 8 6 --add-min-per-cell 2 --add-max-new-per-cell 5 \
    --ref-min-age 4 --ref-max-age 20 --ref-corr-floor 20 \
    --color-tracks-by rbf_status \
    --show \
    --out $OUT
```

Or, after `colcon build` + sourcing the workspace:
`ros2 launch deformable_tracker_ros target_track.launch.py show:=true`.

Every `online-deformation-target-track` flag works (e.g. `--video/--right-video` to replay a
recording, `--target-uv U V`). Left-click in the full-frame window picks the target (and
resets the RBF reference there), right-click clears it.
