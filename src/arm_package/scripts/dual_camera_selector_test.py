#!/usr/bin/env python3
import time
import rclpy

from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String


WRIST_MAX_AGE = 1.5
FIXED_MAX_AGE = 3.0
TEST_SECONDS = 30


class CameraSelector(Node):
    def __init__(self):
        super().__init__('stage3_dual_camera_selector')

        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])

        self.latest = {}
        self.counts = {'FIXED': 0, 'WRIST': 0, 'NONE': 0}
        self.last_source = None
        self.last_report = 0

        self.create_subscription(
            PointStamped,
            '/human/visible_body_median_world',
            lambda msg: self.receive('FIXED', msg), 10
        )

        self.create_subscription(
            PointStamped,
            '/human/wrist/visible_body_median_world',
            lambda msg: self.receive('WRIST', msg), 10
        )

        self.output = self.create_publisher(
            PointStamped,
            '/human/selected_body_median_world', 10
        )

        self.status = self.create_publisher(
            String,
            '/human/selected_camera_source', 10
        )

    def receive(self, source, msg):
        self.latest[source] = msg

    def evaluate(self):
        now = self.get_clock().now().nanoseconds / 1e9
        valid = {}

        limits = {
            'WRIST': WRIST_MAX_AGE,
            'FIXED': FIXED_MAX_AGE
        }

        for source, msg in self.latest.items():
            stamp = (
                msg.header.stamp.sec
                + msg.header.stamp.nanosec * 1e-9
            )
            age = now - stamp

            if 0 <= age <= limits[source]:
                valid[source] = (msg, age)

        if 'WRIST' in valid:
            source = 'WRIST'
            msg, age = valid[source]
            reason = 'PRIMARY'
        elif 'FIXED' in valid:
            source = 'FIXED'
            msg, age = valid[source]
            reason = 'FALLBACK'
        else:
            source = 'NONE'
            reason = 'NO_VALID_SOURCE'

        if source != 'NONE':
            self.output.publish(msg)
            detail = f'{source} ({reason}) | age={age:.3f}s'
        else:
            detail = 'NONE | both sources stale or unavailable'

        from std_msgs.msg import String
        self.status.publish(String(data=source))
        self.counts[source] += 1

        wall_now = time.monotonic()
        if source != self.last_source or wall_now - self.last_report >= 2:
            self.get_logger().info('Selected source: ' + detail)
            self.last_source = source
            self.last_report = wall_now


def main():
    rclpy.init()
    node = CameraSelector()

    print('Testing dual-camera selection and fallback...')
    print(f'Wrist max age: {WRIST_MAX_AGE}s | Fixed max age: {FIXED_MAX_AGE}s')
    print(f'Test duration: {TEST_SECONDS}s')

    start = time.monotonic()

    try:
        while rclpy.ok() and time.monotonic() - start < TEST_SECONDS:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.evaluate()

    except KeyboardInterrupt:
        print('Test interrupted.')

    finally:
        total = sum(node.counts.values())

        print('\n===== SELECTION SUMMARY =====')
        for source, count in node.counts.items():
            percentage = count / total * 100 if total else 0
            print(f'{source}: {count} ({percentage:.1f}%)')

        print('Output: /human/selected_body_median_world')
        print('Source: /human/selected_camera_source')

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
