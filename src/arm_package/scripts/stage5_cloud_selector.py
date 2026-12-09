#!/usr/bin/env python3

import time
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, HistoryPolicy, ReliabilityPolicy
)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


class Stage5CloudSelector(Node):

    def __init__(self):
        super().__init__('stage5_cloud_selector')

        self.latest = {}
        self.last_source = None

        self.max_age = {
            'CANDIDATE_C': 1.5,
            'FIXED': 2.5,
            'WRIST': 2.5
        }
        self.last_published = {
            name: None for name in self.max_age
        }

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.output_pub = self.create_publisher(
            PointCloud2,
            '/stage5/input/human_cloud_world',
            qos
        )

        self.source_pub = self.create_publisher(
            String,
            '/stage5/diagnostic/cloud_source',
            10
        )

        inputs = {
            'CANDIDATE_C': '/stage4/abc/fused_body_cloud_world',
            'FIXED': '/human/visible_body_cloud_world',
            'WRIST': '/human/wrist/visible_body_cloud_world'
        }

        for source, topic in inputs.items():
            self.create_subscription(
                PointCloud2,
                topic,
                lambda msg, s=source: self.cloud_callback(msg, s),
                qos
            )

        self.get_logger().info(
            'Stage5 Cloud Selector initialized. '
            'Priority: C > FIXED > WRIST'
        )

    def cloud_callback(self, msg, source):

        if msg.header.frame_id != 'world':
            return

        stamp = (
            msg.header.stamp.sec * 10**9
            + msg.header.stamp.nanosec
        )

        if stamp <= 0:
            return

        self.latest[source] = (
            msg, time.monotonic(), stamp
        )

        self.select_and_publish()

    def select_and_publish(self):

        now = time.monotonic()
        selected = None
        any_fresh = False

        for source in ('CANDIDATE_C', 'FIXED', 'WRIST'):

            item = self.latest.get(source)

            if item is None:
                continue

            msg, received, stamp = item

            if now - received > self.max_age[source]:
                continue

            any_fresh = True

            if stamp == self.last_published[source]:
                continue

            selected = (source, msg, stamp)
            break

        if selected is None:
            if not any_fresh and self.last_source is not None:
                self.get_logger().warning(
                    'All human cloud sources expired.'
                )
                self.last_source = None
            return

        source, msg, stamp = selected

        self.output_pub.publish(msg)

        source_msg = String()
        source_msg.data = source
        self.source_pub.publish(source_msg)

        self.last_published[source] = stamp

        if source != self.last_source:
            self.get_logger().warning(
                f'Active source changed to {source}'
            )

        self.last_source = source

def main(args=None):

    rclpy.init(args=args)
    node = Stage5CloudSelector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
