#!/usr/bin/env python3

import numpy as np
import rclpy
import message_filters
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_point
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud
from sensor_msgs_py import point_cloud2

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    qos_profile_sensor_data
)

from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from geometry_msgs.msg import PointStamped
from vision_msgs.msg import Detection2DArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


class RGBDHuman3DNode(Node):

    def __init__(self):
        super().__init__('rgbd_human_3d_node')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.info_sub = self.create_subscription(
            CameraInfo,
            '/fixed_cam/camera/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        self.position_pub = self.create_publisher(
            PointStamped,
            '/human/visible_body_median_camera',
            10
        )

        self.world_position_pub = self.create_publisher(
            PointStamped,
            '/human/visible_body_median_world',
            10
        )

        self.cloud_camera_pub = self.create_publisher(
            PointCloud2,
            '/human/visible_body_cloud_camera',
            10
        )

        self.cloud_world_pub = self.create_publisher(
            PointCloud2,
            '/human/visible_body_cloud_world',
            10
        )

        self.quality_pub = self.create_publisher(
            DiagnosticArray,
            '/human/fixed/quality',
            10
        )

        sync_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.mask_sub = message_filters.Subscriber(
            self,
            Image,
            '/yolo/person_mask',
            qos_profile=sync_qos
        )

        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            '/fixed_cam/camera/depth/image_raw',
            qos_profile=sync_qos
        )

        self.detection_sub = message_filters.Subscriber(
            self,
            Detection2DArray,
            '/yolo/person_detections',
            qos_profile=sync_qos
        )

        self.rgb_sub = message_filters.Subscriber(
            self,
            Image,
            '/yolo/person_rgb',
            qos_profile=sync_qos
        )

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.mask_sub, self.depth_sub, self.detection_sub, self.rgb_sub],
            queue_size=30,
            slop=0.1
        )

        self.sync.registerCallback(self.callback)

        self.frame_count = 0

        self.get_logger().info(
            'RGB-D Human 3D Localization initialized.'
        )

    def camera_info_callback(self, msg):

        intrinsics = np.asarray(
            [msg.k[0], msg.k[4], msg.k[2], msg.k[5]],
            dtype=np.float64
        )

        if not np.all(np.isfinite(intrinsics)):
            self.get_logger().error(
                'CameraInfo contains invalid intrinsics'
            )
            return

        fx, fy, cx, cy = intrinsics

        if fx <= 0.0 or fy <= 0.0:
            self.get_logger().error(
                'CameraInfo fx and fy must be positive'
            )
            return

        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)

    def callback(self, mask_msg, depth_msg, detection_msg, rgb_msg):

        if self.fx is None:
            return

        mask_stamp = (
            mask_msg.header.stamp.sec * 1_000_000_000
            + mask_msg.header.stamp.nanosec
        )

        detection_stamp = (
            detection_msg.header.stamp.sec * 1_000_000_000
            + detection_msg.header.stamp.nanosec
        )

        rgb_stamp = (
            rgb_msg.header.stamp.sec * 1_000_000_000
            + rgb_msg.header.stamp.nanosec
        )

        if mask_stamp != detection_stamp:
            self.get_logger().warning(
                'Mask/Detection timestamp mismatch; frame rejected.'
            )
            return

        rgb_mask_skew_ns = abs(mask_stamp - rgb_stamp)

        if rgb_mask_skew_ns > 100_000_000:
            self.get_logger().warning(
                'RGB/Mask timestamp skew exceeds 100 ms '
                f'({rgb_mask_skew_ns / 1e6:.1f} ms); frame rejected.'
            )
            return

        if detection_msg.header.frame_id != mask_msg.header.frame_id:
            self.get_logger().warning(
                'Mask/Detection Frame ID mismatch; frame rejected.'
            )
            return

        if rgb_msg.header.frame_id != mask_msg.header.frame_id:
            self.get_logger().warning(
                'RGB/Mask Frame ID mismatch; frame rejected.'
            )
            return

        if mask_msg.encoding != 'mono8':
            self.get_logger().error('Mask encoding must be mono8')
            return

        if depth_msg.encoding != '32FC1':
            self.get_logger().error('Depth encoding must be 32FC1')
            return

        if rgb_msg.encoding != 'rgb8':
            self.get_logger().error('RGB encoding must be rgb8')
            return

        if mask_msg.header.frame_id != depth_msg.header.frame_id:
            self.get_logger().error('Frame ID mismatch')
            return

        if (mask_msg.width != depth_msg.width or
                mask_msg.height != depth_msg.height):
            self.get_logger().error('Image dimensions mismatch')
            return

        if (rgb_msg.width != mask_msg.width or
                rgb_msg.height != mask_msg.height):
            self.get_logger().error('RGB/Mask dimensions mismatch')
            return

        h = mask_msg.height
        w = mask_msg.width

        if (rgb_msg.step < w * 3 or
                len(rgb_msg.data) < h * rgb_msg.step):
            self.get_logger().error('Invalid RGB data layout')
            return

        if h <= 0 or w <= 0:
            self.get_logger().error('Invalid image dimensions')
            return

        if (mask_msg.step < w or
                len(mask_msg.data) < h * mask_msg.step):
            self.get_logger().error('Invalid Mask data layout')
            return

        if (depth_msg.step < w * 4 or
                depth_msg.step % 4 != 0 or
                len(depth_msg.data) < h * depth_msg.step):
            self.get_logger().error('Invalid Depth data layout')
            return

        mask = np.frombuffer(
            mask_msg.data[:h * mask_msg.step],
            dtype=np.uint8
        ).reshape(h, mask_msg.step)[:, :w]

        depth_dtype = (
            '>f4' if depth_msg.is_bigendian else '<f4'
        )

        depth = np.frombuffer(
            depth_msg.data[:h * depth_msg.step],
            dtype=depth_dtype
        ).reshape(
            h, depth_msg.step // 4
        )[:, :w]

        rgb_image = np.frombuffer(
            rgb_msg.data[:h * rgb_msg.step],
            dtype=np.uint8
        ).reshape(
            h, rgb_msg.step
        )[:, :w * 3].reshape(h, w, 3)

        person_pixels = mask > 0

        # Exclude the suspected Gazebo 1.0m background sentinel.
        valid_depth = (
            np.isfinite(depth) &
            (depth > 0.1) &
            (depth < 3.0) &
            (np.abs(depth - 1.0) > 1e-6)
        )

        valid = person_pixels & valid_depth

        rows, cols = np.where(valid)

        count = len(rows)

        # ===== QUALITY METRICS =====

        total_pixels = float(h * w)
        mask_pixel_count = int(np.count_nonzero(person_pixels))

        mask_coverage = (
            mask_pixel_count / total_pixels
        )

        valid_depth_ratio = (
            count / float(mask_pixel_count)
            if mask_pixel_count > 0 else 0.0
        )

        point_density = count / total_pixels

        z = depth[rows, cols].astype(np.float64)

        depth_mad = (
            float(np.median(np.abs(z - np.median(z))))
            if count > 0 else -1.0
        )

        # One confidence value per person detection.
        confidence_scores = []

        for detection in detection_msg.detections:
            person_scores = []

            for result in detection.results:
                class_name = (
                    result.hypothesis.class_id.strip().lower()
                )

                score = float(result.hypothesis.score)

                if (
                    class_name in ('person', '0')
                    and np.isfinite(score)
                    and 0.0 <= score <= 1.0
                ):
                    person_scores.append(score)

            if person_scores:
                confidence_scores.append(max(person_scores))

        detection_count = len(confidence_scores)

        detection_confidence = (
            float(np.mean(confidence_scores))
            if detection_count > 0 else 0.0
        )

        # Quality report uses the original Depth timestamp.
        quality_msg = DiagnosticArray()
        quality_msg.header = depth_msg.header

        status = DiagnosticStatus()

        status.name = 'fixed_camera_quality'
        status.hardware_id = 'fixed_camera'

        if count < 50 or detection_count == 0:
            status.level = DiagnosticStatus.WARN
            status.message = 'Low quality or insufficient observations'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'Quality metrics computed'

        quality_values = {
            'detection_confidence': detection_confidence,
            'detection_count': detection_count,
            'mask_coverage': mask_coverage,
            'mask_pixel_count': mask_pixel_count,
            'valid_depth_ratio': valid_depth_ratio,
            'valid_depth_points': count,
            'depth_mad_m': depth_mad,
            'point_density': point_density,
            'image_pixel_count': int(total_pixels)
        }

        for key, value in quality_values.items():
            item = KeyValue()
            item.key = key
            item.value = str(value)
            status.values.append(item)

        quality_msg.status.append(status)
        self.quality_pub.publish(quality_msg)

        # Preserve original point-cloud protection.
        if count < 50:
            self.get_logger().info(
                f'Insufficient valid person pixels: {count}'
            )
            return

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

        # Generate XYZ + packed RGB human surface points
        colors = rgb_image[rows, cols].astype(np.uint32)

        rgb_packed = (
            (colors[:, 0] << 16) |
            (colors[:, 1] << 8) |
            colors[:, 2]
        )

        rgb_float = rgb_packed.view(np.float32)

        points = np.empty((count, 4), dtype=np.float32)
        points[:, 0] = x.astype(np.float32)
        points[:, 1] = y.astype(np.float32)
        points[:, 2] = z.astype(np.float32)
        points[:, 3] = rgb_float

        fields = [
            PointField(name='x', offset=0,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12,
                       datatype=PointField.FLOAT32, count=1),
        ]

        cloud_camera = point_cloud2.create_cloud(
            depth_msg.header,
            fields,
            points
        )

        self.cloud_camera_pub.publish(cloud_camera)

        try:
            image_time = rclpy.time.Time.from_msg(
                output.header.stamp,
                clock_type=self.get_clock().clock_type
            )

            transform = self.tf_buffer.lookup_transform(
                'world',
                output.header.frame_id,
                image_time
            )

            world_output = do_transform_point(
                output,
                transform
            )

            world_output.header.stamp = output.header.stamp
            world_output.header.frame_id = 'world'
            self.world_position_pub.publish(world_output)

            # Transform the complete human point cloud into World frame
            cloud_world = do_transform_cloud(
                cloud_camera,
                transform
            )

            cloud_world.header.stamp = depth_msg.header.stamp
            cloud_world.header.frame_id = 'world'

            self.cloud_world_pub.publish(cloud_world)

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

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
