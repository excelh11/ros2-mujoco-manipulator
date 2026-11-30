#!/usr/bin/env python3
"""Publish the odom -> base_link transform from the simulated base odometry.

mujoco_ros2_control publishes the pose of the floating base joint as nav_msgs/Odometry, but a
navigation stack also needs that pose on /tf. This node is the bridge between the two: it reads
the odometry message and republishes the same pose as a transform, so slam_toolbox and Nav2 can
chain map -> odom -> base_link.

The node does not filter or fuse anything. If you add wheel encoders or an IMU later, replacing
it with robot_localization is the natural next step.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdometryTfBroadcaster(Node):
    def __init__(self):
        super().__init__("odometry_tf_broadcaster")

        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        odom_topic = self.get_parameter("odom_topic").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value

        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry, odom_topic, self.handle_odometry, 10
        )

        self.get_logger().info(
            f"Republishing {odom_topic} as {self.odom_frame} -> {self.base_frame}"
        )

    def handle_odometry(self, msg: Odometry) -> None:
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryTfBroadcaster()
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
