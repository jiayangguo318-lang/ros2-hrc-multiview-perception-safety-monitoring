#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType

from std_msgs.msg import Float64, String


class Stage5SafetySupervisor(Node):

    def __init__(self):
        super().__init__('stage5_safety_supervisor')

        self.declare_parameter('warning_distance_m', 0.30)
        self.declare_parameter('stop_distance_m', 0.15)
        self.declare_parameter('data_timeout_sec', 3.0)
        self.declare_parameter('publish_period_sec', 0.2)

        self.warning_distance = float(
            self.get_parameter('warning_distance_m').value
        )
        self.stop_distance = float(
            self.get_parameter('stop_distance_m').value
        )
        self.data_timeout = float(
            self.get_parameter('data_timeout_sec').value
        )
        self.publish_period = float(
            self.get_parameter('publish_period_sec').value
        )

        if not (
            0 < self.stop_distance < self.warning_distance
            and self.data_timeout > 0
            and self.publish_period > 0
        ):
            raise ValueError('Invalid safety parameters')

        self.state = 'SENSOR_INVALID'
        self.reason = 'Waiting for first distance sample'
        self.last_rx_wall = None

        self.state_pub = self.create_publisher(
            String,
            '/stage5/safety/state',
            10
        )

        self.reason_pub = self.create_publisher(
            String,
            '/stage5/safety/reason',
            10
        )

        self.create_subscription(
            Float64,
            '/stage5/diagnostic/min_distance',
            self.distance_callback,
            10
        )

        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            self.publish_period,
            self.timer_callback,
            clock=self.steady_clock
        )

        self.publish_status()

        self.get_logger().info(
            'Safety Supervisor initialized | '
            f'WARNING={self.warning_distance:.3f}m | '
            f'STOP={self.stop_distance:.3f}m | '
            f'TIMEOUT={self.data_timeout:.1f}s'
        )

    def set_state(self, new_state, reason):

        changed = new_state != self.state

        self.state = new_state
        self.reason = reason

        if changed:
            message = f'{new_state}: {reason}'

            if new_state in ('STOP', 'SENSOR_INVALID'):
                self.get_logger().error(message)
            elif new_state == 'WARNING':
                self.get_logger().warning(message)
            else:
                self.get_logger().info(message)

    def distance_callback(self, msg):

        self.last_rx_wall = time.monotonic()
        distance = float(msg.data)

        if not math.isfinite(distance) or distance < 0:
            self.set_state(
                'SENSOR_INVALID',
                f'Invalid distance value: {distance}'
            )
            return

        if distance <= self.stop_distance:
            self.set_state(
                'STOP',
                f'Distance {distance:.4f}m <= STOP threshold'
            )

        elif distance <= self.warning_distance:
            self.set_state(
                'WARNING',
                f'Distance {distance:.4f}m <= WARNING threshold'
            )

        else:
            self.set_state(
                'NORMAL',
                f'Distance {distance:.4f}m'
            )

    def timer_callback(self):

        now = time.monotonic()

        if self.last_rx_wall is None:
            self.set_state(
                'SENSOR_INVALID',
                'Waiting for first distance sample'
            )

        else:
            elapsed = now - self.last_rx_wall

            if elapsed > self.data_timeout:
                self.set_state(
                    'SENSOR_INVALID',
                    f'Distance data timeout: {elapsed:.2f}s'
                )

        self.publish_status()

    def publish_status(self):

        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

        reason_msg = String()
        reason_msg.data = self.reason
        self.reason_pub.publish(reason_msg)


def main(args=None):

    rclpy.init(args=args)
    node = Stage5SafetySupervisor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
