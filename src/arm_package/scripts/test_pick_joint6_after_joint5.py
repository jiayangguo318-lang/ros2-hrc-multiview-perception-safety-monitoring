#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class TestPickJoint6(Node):
    def __init__(self):
        super().__init__('test_pick_joint6_after_joint5')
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


def main():
    rclpy.init()
    node = TestPickJoint6()

    # current pick_low with joint5 = 1.7:
    # [joint1, joint2, joint3, joint4, joint5, joint6]
    base = [
        2.5522,
        0.3062,
        2.3014,
        -0.8812,
        1.7000,
        0.6979
    ]

    # 只测试 joint6：夹爪开口方向
    joint6_candidates = [
        -0.20,
        0.10,
        0.40,
        0.70,
        1.00,
        1.30,
        1.60
    ]

    for j6 in joint6_candidates:
        pose = base.copy()
        pose[5] = j6
        name = f'pick_low_joint6_{j6:.2f}'

        ok = node.move_to(name, pose, duration_sec=3)
        if not ok:
            break

        node.get_logger().info(
            f'Observe pick gripper direction now. joint6 = {j6:.2f}'
        )
        time.sleep(4.0)

    node.get_logger().info('Pick joint6 test finished.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
