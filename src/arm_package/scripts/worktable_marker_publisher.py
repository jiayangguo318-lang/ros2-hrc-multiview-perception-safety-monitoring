#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class WorktableMarkerPublisher(Node):

    def __init__(self):
        super().__init__('worktable_marker_publisher')

        self.publisher = self.create_publisher(
            MarkerArray,
            '/workcell_markers',
            10
        )

        self.timer = self.create_timer(1.0, self.publish_markers)

        self.get_logger().info(
            'Publishing Gazebo-matched worktable markers.'
        )

    def publish_markers(self):

        markers = MarkerArray()

        objects = [
            ('tabletop', 0, (0, 0, 0.785),
             (1.2, 1.0, 0.03), 0.65),

            ('leg_0', 1, (-0.54, -0.44, 0.385),
             (0.06, 0.06, 0.77), 0.45),

            ('leg_1', 2, (-0.54, 0.44, 0.385),
             (0.06, 0.06, 0.77), 0.45),

            ('leg_2', 3, (0.54, -0.44, 0.385),
             (0.06, 0.06, 0.77), 0.45),

            ('leg_3', 4, (0.54, 0.44, 0.385),
             (0.06, 0.06, 0.77), 0.45),
        ]

        for name, marker_id, position, size, shade in objects:

            marker = Marker()

            marker.header.frame_id = 'world'
            marker.header.stamp = self.get_clock().now().to_msg()

            marker.ns = 'gazebo_worktable'
            marker.id = marker_id
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            marker.pose.position.x = float(position[0])
            marker.pose.position.y = float(position[1])
            marker.pose.position.z = float(position[2])
            marker.pose.orientation.w = 1.0

            marker.scale.x = float(size[0])
            marker.scale.y = float(size[1])
            marker.scale.z = float(size[2])

            marker.color.r = shade
            marker.color.g = shade
            marker.color.b = shade
            marker.color.a = 1.0

            markers.markers.append(marker)

        self.publisher.publish(markers)


def main():
    rclpy.init()

    node = WorktableMarkerPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
