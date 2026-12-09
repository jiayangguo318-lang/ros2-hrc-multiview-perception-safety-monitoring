#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class PickSequenceV2(Node):
    def __init__(self):
        super().__init__('pick_sequence_v2')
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
    node = PickSequenceV2()

    # joint order:
    # joint1, joint2, joint3, joint4, joint5, joint6
    #
    # Task direction:
    # pick from right-front side -> place to left-front side

    waypoints = [
        ('home', [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ], 4),

        # 高处先转到抓取区域附近，避免一开始动作太猛
        ('approach_high', [
            1.25, -0.35, -1.15, 1.25, -1.20, -0.10
        ], 3),

        # 抓取点上方
        ('pre_grasp', [
            1.55, -0.18, -1.55, 1.55, -1.35, -0.10
        ], 3),

        # 下降到抓取位
        ('grasp', [
            1.60, 0.08, -1.95, 1.90, -1.68, -0.10
        ], 3),

        # 停顿，模拟夹爪闭合 / attach object
        ('grasp_pause', [
            1.60, 0.08, -1.95, 1.90, -1.68, -0.10
        ], 1),

        # 垂直/近似垂直抬起
        ('lift', [
            1.60, -0.22, -1.45, 1.55, -1.35, -0.10
        ], 3),

        # 高处转移到左前方，给后续避障留空间
        ('transfer_high', [
            0.65, -0.35, -1.20, 1.35, -1.25, -0.10
        ], 4),

        # 放置区上方
        ('pre_place', [
            0.45, -0.18, -1.55, 1.55, -1.35, -0.10
        ], 3),

        # 下降放置
        ('place', [
            0.45, 0.08, -1.95, 1.90, -1.68, -0.10
        ], 3),

        # 停顿，模拟夹爪打开 / detach object
        ('place_pause', [
            0.45, 0.08, -1.95, 1.90, -1.68, -0.10
        ], 1),

        # 抬起离开放置区
        ('retreat', [
            0.45, -0.22, -1.45, 1.55, -1.35, -0.10
        ], 3),

        ('home_return', [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ], 4),
    ]

    for name, positions, duration in waypoints:
        ok = node.move_to(name, positions, duration_sec=duration)
        if not ok:
            node.get_logger().error(f'Stopping because {name} failed.')
            break

        if name == 'grasp_pause':
            node.get_logger().info('--- Simulated gripper close / attach object ---')
            time.sleep(1.0)
        elif name == 'place_pause':
            node.get_logger().info('--- Simulated gripper open / detach object ---')
            time.sleep(1.0)
        else:
            time.sleep(0.3)

    node.get_logger().info('Pick sequence v2 finished.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
