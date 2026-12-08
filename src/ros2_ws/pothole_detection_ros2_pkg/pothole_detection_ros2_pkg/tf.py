#!/usr/bin/env python3
# zed_camera_tf_broadcaster.py
#
# Publishes a static TF from "map" (ground) to "zed_left_camera_frame"
# Camera is upright (no tilt) and ~0.5m above ground.

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
import tf2_ros

class ZedCameraTF(Node):
    def __init__(self):
        super().__init__('zed_camera_tf_broadcaster')

        self.broadcaster = tf2_ros.StaticTransformBroadcaster(self)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "zed_left_camera_frame"

        # Position of camera in map frame
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.5  # ~half a meter above ground

        # Upright camera (no tilt): identity quaternion
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0

        self.broadcaster.sendTransform(t)
        self.get_logger().info("Published static TF: map -> zed_left_camera_frame (upright, z=0.5m)")

def main(args=None):
    rclpy.init(args=args)
    node = ZedCameraTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
