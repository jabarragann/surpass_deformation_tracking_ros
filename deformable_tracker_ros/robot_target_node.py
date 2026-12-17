"""Send the tracked target to the robot.

Subscribes to ``target_topic`` (``PointStamped``, default
``/deformable_tracker/target/point_world``, ~3 Hz) and keeps only the latest point. Every
``period`` seconds (default 1 s) the latest point is sent to the robot as a ``MoveRCM``
goal. A new command is not sent while the previous call is still pending, and by default a
point is not re-sent if no new one has arrived since the last command.

    ros2 run deformable_tracker_ros robot_target_node
    ros2 run deformable_tracker_ros robot_target_node --ros-args -p period:=2.0 -p dry_run:=true
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from surpass_interfaces.srv import MoveRCM
import numpy as np


class RobotTargetNode(Node):
    def __init__(self):
        super().__init__("robot_target_sender")
        self.declare_parameter("target_topic", "/deformable_tracker/target/point_world")
        self.declare_parameter("service", "/surpass_robot/rcm/marking_laser/move")
        self.declare_parameter("period", 0.5)
        self.declare_parameter("resend_stale", False)  # re-send the same point if nothing new
        self.declare_parameter("dry_run", False)       # log only, do not call the service
        p = self.get_parameter
        self._resend_stale = p("resend_stale").value
        self._dry_run = p("dry_run").value
        self._latest: PointStamped | None = None
        self._average_point: Point | None = None
        self._is_new = False
        self._pending = None

        self._alpha = 0.75

        self.client = self.create_client(MoveRCM, p("service").value)
        self.create_subscription(PointStamped, p("target_topic").value, self._on_point, 1)
        self.create_timer(float(p("period").value), self._tick)
        self.get_logger().info(f"{p('target_topic').value} -> {p('service').value} "
                               f"every {p('period').value}s (dry_run={self._dry_run})")

    def _on_point(self, msg: PointStamped) -> None:
        self._latest, self._is_new = msg, True
        p = self._latest.point
        p = np.array([ p.x, p.y, p.z ])
        if self._average_point is None:
            self._average_point = p
        else:
            self._average_point = self._alpha * p + (1.0 - self._alpha) * self._average_point

    def _tick(self) -> None:
        if self._latest is None or not (self._is_new or self._resend_stale):
            return
        if self._pending is not None and not self._pending.done():
            self.get_logger().warn("previous move call still pending; skipping this tick")
            return
        pt = Point()
        pt.x = self._average_point[0]
        pt.y = self._average_point[1]
        pt.z = self._average_point[2]
        self._is_new = False
        if self._dry_run:
            self.get_logger().info(f"[dry_run] goal x={pt.x:.4f} y={pt.y:.4f} z={pt.z:.4f}")
            return
        if not self.client.service_is_ready():
            self.get_logger().warn(f"service {self.client.srv_name} not available")
            self._is_new = True   # keep the point for the next tick
            return
        req = MoveRCM.Request()
        req.goal = Point(x=pt.x, y=pt.y, z=pt.z)
        self._pending = self.client.call_async(req)
        self._pending.add_done_callback(
            lambda f, r=req: self._on_result(f, r.goal))

    def _on_result(self, fut, goal: Point) -> None:
        try:
            res = fut.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"move call failed: {e}")
            return
        log = self.get_logger().info if res.success else self.get_logger().warn
        log(f"goal ({goal.x:.4f}, {goal.y:.4f}, {goal.z:.4f}): "
            f"success={res.success} {res.message}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotTargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
