#!/usr/bin/env python3

import math
import time
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy
)

from message_filters import Subscriber, ApproximateTimeSynchronizer

from sensor_msgs.msg import PointCloud2
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs_py import point_cloud2


class Stage4ABCFusion(Node):

    def __init__(self):
        super().__init__('stage4_abc_fusion')

        self.declare_parameter('method', 'A')
        self.declare_parameter('sync_slop', 0.1)
        self.declare_parameter('voxel_size', 0.03)
        self.declare_parameter('quality_reference_coverage', 0.02)
        self.declare_parameter('quality_time_constant', 0.1)

        self.method = str(
            self.get_parameter('method').value
        ).upper()

        if self.method not in ('A', 'B', 'C'):
            raise ValueError('method must be A, B, or C')

        self.slop = float(
            self.get_parameter('sync_slop').value
        )

        self.voxel_size = float(
            self.get_parameter('voxel_size').value
        )

        self.reference_coverage = float(
            self.get_parameter(
                'quality_reference_coverage'
            ).value
        )

        self.time_constant = float(
            self.get_parameter(
                'quality_time_constant'
            ).value
        )

        self.quality_cache = {
            'fixed': {},
            'wrist': {}
        }

        self.pending_pairs = []
        self.pending_quality_drops = 0
        self.max_quality_cache = 300
        self.max_pending_pairs = 100
        self.quality_wait_timeout = 1.0

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
            reliability=ReliabilityPolicy.RELIABLE
        )

        if self.method == 'A':

            # Baseline A: fixed camera only.
            # Do not wait for wrist camera data.
            self.fixed_sub = self.create_subscription(
                PointCloud2,
                '/human/visible_body_cloud_world',
                self.fixed_only_callback,
                qos
            )

        else:

            # Baseline B and Candidate C:
            # synchronized dual-camera inputs.
            self.fixed_sub = Subscriber(
                self,
                PointCloud2,
                '/human/visible_body_cloud_world',
                qos_profile=qos
            )

            self.wrist_sub = Subscriber(
                self,
                PointCloud2,
                '/human/wrist/visible_body_cloud_world',
                qos_profile=qos
            )

            self.sync = ApproximateTimeSynchronizer(
                [self.fixed_sub, self.wrist_sub],
                queue_size=30,
                slop=self.slop
            )

            self.sync.registerCallback(self.callback)

            if self.method == 'C':

                self.quality_subs = [
                    self.create_subscription(
                        DiagnosticArray,
                        '/human/fixed/quality',
                        lambda msg: self.quality_callback(msg, 'fixed'),
                        qos
                    ),
                    self.create_subscription(
                        DiagnosticArray,
                        '/human/wrist/quality',
                        lambda msg: self.quality_callback(msg, 'wrist'),
                        qos
                    )
                ]

                self.pending_timer = self.create_timer(
                    0.25,
                    self.drain_pending_pairs
                )

        self.output_pub = self.create_publisher(
            PointCloud2,
            '/stage4/abc/fused_body_cloud_world',
            10
        )

        self.pair_count = 0

        self.get_logger().info(
            f'ABC Fusion initialized | '
            f'Method={self.method} | '
            f'Slop={self.slop * 1000:.0f} ms | '
            f'Voxel={self.voxel_size:.3f} m'
        )

    @staticmethod
    def stamp_ns(msg):
        return (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )

    def quality_callback(self, msg, camera):

        if not msg.status:
            return

        values = {}

        for item in msg.status[0].values:
            try:
                values[item.key] = float(item.value)
            except (ValueError, TypeError):
                continue

        stamp = self.stamp_ns(msg)
        cache = self.quality_cache[camera]
        cache[stamp] = values

        while len(cache) > self.max_quality_cache:
            cache.pop(next(iter(cache)))

        self.drain_pending_pairs()

    def drain_pending_pairs(self):

        now = time.monotonic()
        remaining = []

        for fixed_msg, wrist_msg, queued_at in self.pending_pairs:

            fs = self.stamp_ns(fixed_msg)
            ws = self.stamp_ns(wrist_msg)

            ready = (
                fs in self.quality_cache['fixed']
                and ws in self.quality_cache['wrist']
            )

            if ready:
                self.callback(fixed_msg, wrist_msg)

            elif now - queued_at <= self.quality_wait_timeout:
                remaining.append((fixed_msg, wrist_msg, queued_at))

            else:
                self.pending_quality_drops += 1

        self.pending_pairs = remaining

        if (
            self.pending_quality_drops > 0
            and self.pending_quality_drops % 10 == 0
        ):
            self.get_logger().warning(
                f'Quality matching drops: {self.pending_quality_drops}'
            )

    @staticmethod
    def cloud_to_numpy(msg):

        raw = point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )

        if isinstance(raw, np.ndarray) and raw.dtype.names:
            points = np.column_stack((
                raw['x'],
                raw['y'],
                raw['z']
            ))
        else:
            points = np.asarray(raw, dtype=np.float32)

        if points.size == 0:
            return np.empty((0, 3), dtype=np.float32)

        points = points.reshape(-1, 3)

        return points[
            np.all(np.isfinite(points), axis=1)
        ].astype(np.float32)

    def camera_quality(self, quality, age_seconds):

        confidence = float(np.clip(
            quality.get('detection_confidence', 0.0),
            0.0, 1.0
        ))

        coverage = max(
            0.0,
            quality.get('mask_coverage', 0.0)
        )

        coverage_score = (
            coverage / (coverage + self.reference_coverage)
            if coverage > 0 else 0.0
        )

        depth_ratio = float(np.clip(
            quality.get('valid_depth_ratio', 0.0),
            0.0, 1.0
        ))

        if (
            quality.get('detection_count', 0) < 1
            or quality.get('valid_depth_points', 0) < 50
        ):
            return 0.0

        time_score = math.exp(
            -max(0.0, age_seconds) / self.time_constant
        )

        product = (
            confidence * coverage_score
            * depth_ratio * time_score
        )

        return product ** 0.25 if product > 0 else 0.0

    @staticmethod
    def voxel_centroids(points, voxel_size):

        if len(points) == 0:
            return {}

        keys = np.floor(
            points / voxel_size
        ).astype(np.int64)

        unique_keys, inverse = np.unique(
            keys,
            axis=0,
            return_inverse=True
        )

        sums = np.zeros(
            (len(unique_keys), 3),
            dtype=np.float64
        )

        counts = np.bincount(inverse)

        np.add.at(sums, inverse, points)

        centroids = sums / counts[:, None]

        return {
            tuple(key): centroid
            for key, centroid in zip(
                unique_keys,
                centroids
            )
        }

    def quality_aware_fusion(
        self,
        fixed,
        wrist,
        fixed_stamp,
        wrist_stamp,
        fixed_quality,
        wrist_quality
    ):

        latest_stamp = max(
            fixed_stamp,
            wrist_stamp
        )

        fixed_age = (
            latest_stamp - fixed_stamp
        ) / 1e9

        wrist_age = (
            latest_stamp - wrist_stamp
        ) / 1e9

        q_fixed = self.camera_quality(
            fixed_quality, fixed_age
        )

        q_wrist = self.camera_quality(
            wrist_quality, wrist_age
        )

        fixed_voxels = self.voxel_centroids(
            fixed,
            self.voxel_size
        )

        wrist_voxels = self.voxel_centroids(
            wrist,
            self.voxel_size
        )

        fused = []

        for key in set(fixed_voxels) | set(wrist_voxels):

            has_fixed = key in fixed_voxels
            has_wrist = key in wrist_voxels

            if has_fixed and has_wrist:

                denominator = q_fixed + q_wrist

                if denominator <= 1e-9:
                    continue

                point = (
                    q_fixed * fixed_voxels[key]
                    + q_wrist * wrist_voxels[key]
                ) / denominator

            elif has_fixed and q_fixed >= 0.05:
                point = fixed_voxels[key]

            elif has_wrist and q_wrist >= 0.05:
                point = wrist_voxels[key]

            else:
                continue

            fused.append(point)

        if fused:
            output = np.asarray(
                fused,
                dtype=np.float32
            )
        else:
            output = np.empty((0, 3), dtype=np.float32)

        return output, q_fixed, q_wrist

    def fixed_only_callback(self, fixed_msg):

        start = time.perf_counter()

        if fixed_msg.header.frame_id != 'world':
            self.get_logger().warning(
                'Baseline A requires World-frame input.'
            )
            return

        fixed = self.cloud_to_numpy(fixed_msg)

        output_msg = point_cloud2.create_cloud_xyz32(
            fixed_msg.header,
            fixed
        )

        self.output_pub.publish(output_msg)

        elapsed_ms = (
            time.perf_counter() - start
        ) * 1000.0

        self.pair_count += 1

        if self.pair_count % 10 == 0:
            self.get_logger().info(
                f'Method=A | Frames={self.pair_count} | '
                f'Fixed={len(fixed)} | Wrist=N/A | '
                f'Output={len(fixed)} | '
                f'Skew=N/A | Processing={elapsed_ms:.2f} ms'
            )

    def callback(self, fixed_msg, wrist_msg):

        start = time.perf_counter()

        if (
            fixed_msg.header.frame_id != 'world'
            or wrist_msg.header.frame_id != 'world'
        ):
            self.get_logger().warning(
                'Input clouds must both use world frame.'
            )
            return

        fixed = self.cloud_to_numpy(fixed_msg)
        wrist = self.cloud_to_numpy(wrist_msg)

        fixed_stamp = self.stamp_ns(fixed_msg)
        wrist_stamp = self.stamp_ns(wrist_msg)

        skew_ms = abs(
            fixed_stamp - wrist_stamp
        ) / 1e6

        fixed_quality = None
        wrist_quality = None

        if self.method == 'C':

            fixed_quality = self.quality_cache['fixed'].get(
                fixed_stamp
            )

            wrist_quality = self.quality_cache['wrist'].get(
                wrist_stamp
            )

            if fixed_quality is None or wrist_quality is None:

                if len(self.pending_pairs) >= self.max_pending_pairs:
                    self.pending_pairs.pop(0)
                    self.pending_quality_drops += 1

                self.pending_pairs.append((
                    fixed_msg,
                    wrist_msg,
                    time.monotonic()
                ))
                return

        q_fixed = 0.0
        q_wrist = 0.0

        if self.method == 'A':

            output = fixed

        elif self.method == 'B':

            output = np.vstack((fixed, wrist))

        else:

            output, q_fixed, q_wrist = (
                self.quality_aware_fusion(
                    fixed,
                    wrist,
                    fixed_stamp,
                    wrist_stamp,
                    fixed_quality,
                    wrist_quality
                )
            )

        output_msg = point_cloud2.create_cloud_xyz32(
            fixed_msg.header,
            output
        )

        self.output_pub.publish(output_msg)

        elapsed_ms = (
            time.perf_counter() - start
        ) * 1000.0

        weight_sum = q_fixed + q_wrist

        weight_fixed = (
            q_fixed / weight_sum
            if weight_sum > 1e-9 else 0.0
        )

        weight_wrist = (
            q_wrist / weight_sum
            if weight_sum > 1e-9 else 0.0
        )

        quality_detail = ''

        if self.method == 'C':
            quality_detail = (
                f' | Conf(F/W)='
                f'{fixed_quality["detection_confidence"]:.3f}/'
                f'{wrist_quality["detection_confidence"]:.3f}'
                f' | Coverage(F/W)='
                f'{fixed_quality["mask_coverage"]:.4f}/'
                f'{wrist_quality["mask_coverage"]:.4f}'
                f' | Depth(F/W)='
                f'{fixed_quality["valid_depth_ratio"]:.3f}/'
                f'{wrist_quality["valid_depth_ratio"]:.3f}'
            )

        self.pair_count += 1

        if self.pair_count % 10 == 0:

            self.get_logger().info(
                f'Method={self.method} | '
                f'Pairs={self.pair_count} | '
                f'Fixed={len(fixed)} | '
                f'Wrist={len(wrist)} | '
                f'Output={len(output)} | '
                f'Skew={skew_ms:.1f} ms | '
                f'Q_fixed={q_fixed:.3f} | '
                f'Q_wrist={q_wrist:.3f} | '
                f'W_fixed={weight_fixed:.3f} | '
                f'W_wrist={weight_wrist:.3f}'
                f'{quality_detail} | '
                f'Processing={elapsed_ms:.2f} ms'
            )


def main(args=None):

    rclpy.init(args=args)

    node = Stage4ABCFusion()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
