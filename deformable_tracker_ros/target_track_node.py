"""ROS 2 wrapper around ``online-deformation-target-track`` (surpass_vision_track).

All tracking / depth / RBF / GUI logic lives in surpass_vision_track; this node only:

* subscribes to the camera pose ``--pose-topic`` (default
  ``/surpass_robot/stereo_camera/measured_cp``, ``T_world<-camera``: kinematics + hand-eye),
* publishes every target sample (one per depth+RBF update) as
  ``<prefix>/target/point_camera`` (``PointStamped``, camera frame) and
  ``<prefix>/target/point_world`` (``PointStamped``, the pose's frame, using the latest pose),
* lets the target be picked over ROS: ``<prefix>/target/set_uv`` (``geometry_msgs/Point``,
  x=u, y=v full-resolution pixel) and ``<prefix>/target/clear`` (``std_msgs/Empty``).

Every ``online-deformation-target-track`` option is accepted (``--show`` for the two
windows, ``--video``/``--right-video`` for a recording, ``--target-uv``, ...), except
``--plot``. Stamps are the frame's capture time.

Run from the env that has fast_tissue_rec + surpass_vision_track, with ROS sourced::

    source /opt/ros/jazzy/setup.bash
    /home/jbarrag3/pyvenv/surpass-phase2/bin/python -m deformable_tracker_ros.target_track_node \\
        --camera-name camera --show --seed akaze --seed-bbox 420 0 1500 1080 \\
        --ncc-kill 0.60 --resample-min-tracks 40 --kernel gaussian --sigma-mm 5 \\
        --smoothing 1e-4 --out ~/deformable_runs/$(date +%y-%m-%d_%H%M%S)
"""
from __future__ import annotations

import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty

from surpass_vision_track.lib.robot_frame import LatestPose, cam_to_world, pose_to_matrix
from surpass_vision_track.lib.target_tracking import TargetSample
from surpass_vision_track.scripts.online_deformation_target_track_based_on_v2 import (
    build_app,
    build_parser,
    save_outputs,
)


class TargetTrackNode(Node):
    def __init__(self, app, pose_topic: str, prefix: str, camera_frame: str):
        super().__init__("deformable_target_tracker")
        self.app, self.camera_frame = app, camera_frame
        self.pose = LatestPose()
        self._world_frame = "world"
        # monotonic (pipeline clock) -> ROS time, same machine
        self._mono_to_ros = self.get_clock().now().nanoseconds * 1e-9 - time.monotonic()
        prefix = prefix.rstrip("/")
        self.pub_cam = self.create_publisher(PointStamped, f"{prefix}/target/point_camera", 10)
        self.pub_world = self.create_publisher(PointStamped, f"{prefix}/target/point_world", 10)
        self.create_subscription(PoseStamped, pose_topic, self._on_pose, 10)
        self.create_subscription(Point, f"{prefix}/target/set_uv", self._on_set_uv, 1)
        self.create_subscription(Empty, f"{prefix}/target/clear", self._on_clear, 1)
        self._warned_no_pose = False
        self.get_logger().info(f"pose from {pose_topic}; publishing {prefix}/target/point_camera "
                               f"and {prefix}/target/point_world")

    # ------------------------------------------------------------ inputs
    def _on_pose(self, msg: PoseStamped) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        if q.x == q.y == q.z == q.w == 0.0:          # robot not ready: all-zero pose
            return
        self.pose.set(pose_to_matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
        self._world_frame = msg.header.frame_id or "world"

    def _on_set_uv(self, msg: Point) -> None:
        if self.app.tt is None:
            self.get_logger().warn("pipeline not started yet; set_uv ignored")
            return
        self.app.set_target(float(msg.x), float(msg.y))

    def _on_clear(self, _msg: Empty) -> None:
        self.app.clear_target()

    # ----------------------------------------------------------- outputs
    def on_sample(self, s: TargetSample) -> None:
        """TargetTracker listener (runs on the depth thread)."""
        stamp = Time(nanoseconds=int((s.t_capture + self._mono_to_ros) * 1e9)).to_msg()
        self.pub_cam.publish(self._point(s.xyz, stamp, self.camera_frame))
        T, _ = self.pose.get()          # latest robot measurement at publish time
        if T is None:
            if not self._warned_no_pose:
                self.get_logger().warn("no camera pose received yet; point_world not published")
                self._warned_no_pose = True
            return
        self.pub_world.publish(self._point(cam_to_world(s.xyz, T), stamp, self._world_frame))

    @staticmethod
    def _point(xyz, stamp, frame_id: str) -> PointStamped:
        m = PointStamped()
        m.header.stamp, m.header.frame_id = stamp, frame_id
        m.point.x, m.point.y, m.point.z = (float(c) for c in xyz)
        return m


def main(argv: list[str] | None = None) -> None:
    argv = sys.argv if argv is None else argv
    ap = build_parser(__doc__)
    ros = ap.add_argument_group("ROS")
    ros.add_argument("--pose-topic", default="/surpass_robot/stereo_camera/measured_cp")
    ros.add_argument("--topic-prefix", default="/deformable_tracker")
    ros.add_argument("--camera-frame", default="stereo_camera",
                     help="frame_id of point_camera")
    args = ap.parse_args(remove_ros_args(argv)[1:])

    # keep Python's KeyboardInterrupt: the pipeline's main loop handles Ctrl+C and saves results
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    app, producer, out, source = build_app(args)
    node = TargetTrackNode(app, args.pose_topic, args.topic_prefix, args.camera_frame)
    app.target.add_listener(node.on_sample)
    executor = SingleThreadedExecutor()   # MultiThreaded busy-spins and starves the pipeline
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True, name="ros-spin")
    spin.start()
    try:
        res = app.run()             # GUI + pipeline on the main thread
    finally:
        producer.release()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    save_outputs(app, res, producer, out, source)


if __name__ == "__main__":
    main()
