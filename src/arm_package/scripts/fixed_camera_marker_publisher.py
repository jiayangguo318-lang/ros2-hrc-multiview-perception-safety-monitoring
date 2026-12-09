#!/usr/bin/env python3

import math
import rclpy

from rclpy.node import Node
from visualization_msgs.msg import Marker


class FixedCameraMarkerPublisher(Node):

    def __init__(self):
        super().__init__('fixed_camera_marker_publisher')

        self.publisher = self.create_publisher(
            Marker,
            '/fixed_camera_marker',
            10
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_marker
        )

        self.get_logger().info(
            'Fixed RGB-D camera mesh marker initialized.'
        )

    def publish_marker(self):

        marker = Marker()

        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'fixed_camera'
        marker.id = 0

        marker.type = Marker.MESH_RESOURCE
        marker.action = Marker.ADD

        marker.mesh_resource = (
            'package://arm_package/meshes/'
            'fixed_rgbd_camera_gazebo.stl'
        )

        marker.mesh_use_embedded_materials = False

        # Gazebo model position
        marker.pose.position.x = -1.63511897
        marker.pose.position.y = -1.54036930
        marker.pose.position.z = 0.0

        # Gazebo model yaw
        yaw = 0.74541948

        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = math.sin(yaw / 2.0)
        marker.pose.orientation.w = math.cos(yaw / 2.0)

        # Original Gazebo mesh scale
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0

        marker.color.r = 0.75
        marker.color.g = 0.75
        marker.color.b = 0.75
        marker.color.a = 1.0

        self.publisher.publish(marker)


def main():

    rclpy.init()

    node = FixedCameraMarkerPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
