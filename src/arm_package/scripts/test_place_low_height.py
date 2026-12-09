#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class TestPlaceLowHeight(Node):
    def __init__(self):
        super().__init__('test_place_low_height')
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )
        self.joint_names = [
            'joint1', 'joint2', 'joint3',
            'joint4', 'joint5', 'joint6'
        ]

    def move_to(self, name, positions, duration_sec=3):
        self.get_logger().info(f'===== Moving to {name} =====')
        self.get_logger().info(f'positions = {positions}')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = [0.0] * 6
        point.time_from_start = Duration(sec=duration_sec, nanosec=0)

        goal.trajectory.points.append(point)

        self.client.wait_for_server()
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'Goal {name} rejected')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        self.get_logger().info(f'Goal {name} finished with error_code: {result.error_code}')
        return result.error_code == 0


def blend(low, high, ratio):
    return [
        low[i] + ratio * (high[i] - low[i])
        for i in range(6)
    ]


def main():
    rclpy.init()
    node = TestPlaceLowHeight()

    place_high = [
        1.3193,
        -0.1490,
        2.0694,
        -0.3875,
        1.4079,
        1.9793
    ]

    old_place_low = [
        1.2286,
        0.2957,
        2.4124,
        -1.1447,
        1.3717,
        1.9825
    ]

    candidates = [
        ("place_low_raise_20_percent", blend(old_place_low, place_high, 0.20)),
        ("place_low_raise_30_percent", blend(old_place_low, place_high, 0.30)),
        ("place_low_raise_40_percent", blend(old_place_low, place_high, 0.40)),
        ("place_low_raise_50_percent", blend(old_place_low, place_high, 0.50)),
    ]

    # 先去 place_high，再依次测试不同高度的 place_low
    node.move_to("place_high", place_high, duration_sec=4)
    time.sleep(2.0)

    for name, pose in candidates:
        node.move_to(name, pose, duration_sec=3)
        node.get_logger().info(f'Observe this place height: {name}')
        time.sleep(4.0)
        node.move_to("back_to_place_high", place_high, duration_sec=3)
        time.sleep(1.5)

    node.get_logger().info("Place low height test finished.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
