#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class ArmDemoMotion(Node):
    def __init__(self):
        super().__init__("arm_demo_motion")

        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/arm_position_controller/commands",
            10
        )

        # 每一组都是 [joint1, joint2, joint3, joint4, joint5, joint6]
        # 单位：rad
        self.key_poses = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.25, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.25, 0.18, 0.0, 0.0, 0.0, 0.0],
            [0.25, 0.18, -0.18, 0.0, 0.0, 0.0],
            [0.25, 0.18, -0.18, 0.25, 0.0, 0.0],
            [0.25, 0.18, -0.18, 0.25, 0.18, 0.25],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ]

    def publish_pose(self, pose):
        msg = Float64MultiArray()
        msg.data = pose
        self.publisher.publish(msg)

    def interpolate(self, start, end, steps):
        trajectory = []

        for i in range(steps + 1):
            alpha = i / steps
            pose = []

            for s, e in zip(start, end):
                value = s + alpha * (e - s)
                pose.append(value)

            trajectory.append(pose)

        return trajectory

    def move_smoothly(self, start_pose, end_pose, duration=3.0, frequency=30):
        steps = int(duration * frequency)
        dt = 1.0 / frequency

        trajectory = self.interpolate(start_pose, end_pose, steps)

        for pose in trajectory:
            self.publish_pose(pose)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(dt)

    def run_demo(self):
        self.get_logger().info("Starting smooth 6-DOF arm demo motion...")

        time.sleep(1.0)

        for i in range(len(self.key_poses) - 1):
            start_pose = self.key_poses[i]
            end_pose = self.key_poses[i + 1]

            self.get_logger().info(f"Moving from pose {i} to pose {i + 1}")
            self.move_smoothly(start_pose, end_pose, duration=3.0, frequency=30)

        self.get_logger().info("Smooth demo motion finished.")


def main(args=None):
    rclpy.init(args=args)

    node = ArmDemoMotion()

    try:
        node.run_demo()
    except KeyboardInterrupt:
        node.get_logger().info("Demo interrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
