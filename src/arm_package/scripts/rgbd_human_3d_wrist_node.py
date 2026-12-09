#!/usr/bin/env python3

import numpy as np
import rclpy
import message_filters
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_point

from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped


class RGBDHuman3DNode(Node):

    def __init__(self):
        super().__init__('rgbd_human_3d_wrist_node')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.info_sub = self.create_subscription(
            CameraInfo,
            '/wrist_cam/camera/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        self.position_pub = self.create_publisher(
            PointStamped,
            '/human/wrist/visible_body_median_camera',
            10
        )

        self.world_position_pub = self.create_publisher(
            PointStamped,
            '/human/wrist/visible_body_median_world',
            10
        )

        self.mask_sub = message_filters.Subscriber(
            self,
            Image,
            '/yolo_wrist/person_mask',
            qos_profile=qos_profile_sensor_data
        )

        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            '/wrist_cam/camera/depth/image_raw',
            qos_profile=qos_profile_sensor_data
        )

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.mask_sub, self.depth_sub],
            queue_size=30,
            slop=0.1
        )

        self.sync.registerCallback(self.callback)

        self.frame_count = 0

        self.get_logger().info(
            'Wrist RGB-D Human 3D Localization initialized.'
        )

    def camera_info_callback(self, msg):

        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]

    def callback(self, mask_msg, depth_msg):

        if self.fx is None:
            return

        if mask_msg.encoding != 'mono8':
            self.get_logger().error('Mask encoding must be mono8')
            return

        if depth_msg.encoding != '32FC1':
            self.get_logger().error('Depth encoding must be 32FC1')
            return

        if mask_msg.header.frame_id != depth_msg.header.frame_id:
            self.get_logger().error('Frame ID mismatch')
            return

        if (mask_msg.width != depth_msg.width or
                mask_msg.height != depth_msg.height):
            self.get_logger().error('Image dimensions mismatch')
            return

        h = mask_msg.height
        w = mask_msg.width

        mask = np.frombuffer(
            mask_msg.data,
            dtype=np.uint8
        ).reshape(h, mask_msg.step)[:, :w]

        depth_dtype = (
            '>f4' if depth_msg.is_bigendian else '<f4'
        )

        depth = np.frombuffer(
            depth_msg.data,
            dtype=depth_dtype
        ).reshape(
            h, depth_msg.step // 4
        )[:, :w]

        person_pixels = mask > 0

        valid_depth = (
            np.isfinite(depth) &
            (depth > 0.1) &
            (depth < 3.0)
        )

        valid = person_pixels & valid_depth

        rows, cols = np.where(valid)

        count = len(rows)

        if count < 50:
            self.get_logger().info(
                f'Insufficient valid person pixels: {count}'
            )
            return

        z = depth[rows, cols].astype(np.float64)

        x = (cols - self.cx) * z / self.fx
        y = (rows - self.cy) * z / self.fy

        X = float(np.median(x))
        Y = float(np.median(y))
        Z = float(np.median(z))

        output = PointStamped()
        output.header = depth_msg.header

        output.point.x = X
        output.point.y = Y
        output.point.z = Z

        self.position_pub.publish(output)

        try:
            image_time = rclpy.time.Time.from_msg(
                output.header.stamp,
                clock_type=self.get_clock().clock_type
            )

            transform = self.tf_buffer.lookup_transform(
                'world',
                output.header.frame_id,
                image_time,
                timeout=Duration(seconds=0.2)
            )

            world_output = do_transform_point(
                output,
                transform
            )

            world_output.header.stamp = output.header.stamp
            world_output.header.frame_id = 'world'
            self.world_position_pub.publish(world_output)

            self.get_logger().info(
                f'World XYZ: '
                f'[{world_output.point.x:.3f}, '
                f'{world_output.point.y:.3f}, '
                f'{world_output.point.z:.3f}] m'
            )

        except TransformException as ex:
            self.get_logger().warning(
                f'World transform unavailable: {ex}'
            )

        self.frame_count += 1

        self.get_logger().info(
            f'Frame: {self.frame_count} | '
            f'Valid pixels: {count} | '
            f'Camera XYZ: '
            f'[{X:.3f}, {Y:.3f}, {Z:.3f}] m'
        )


def main():

    rclpy.init()

    node = RGBDHuman3DNode()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
