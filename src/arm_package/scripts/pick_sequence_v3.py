#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class PickSequenceV3(Node):
    def __init__(self):
        super().__init__('pick_sequence_v3')
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.joint_names = [
            'joint1', 'joint2', 'joint3',
            'joint4', 'joint5', 'joint6'
        ]

    def move_to(self, name, positions, duration_sec=4):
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
    node = PickSequenceV3()

    # joint order: joint1, joint2, joint3, joint4, joint5, joint6
    # Demo direction: pick from right-front cube -> place to left-front area

    waypoints = [
        ('home', [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ], 4),

        # 到方块上方附近，先高一点，动作更安全
        ('pick_high', [
            1.35, -0.35, -1.35, 1.50, -1.35, -0.10
        ], 4),

        # 靠近方块，模拟抓取
        ('pick_low', [
            1.45, -0.05, -1.85, 1.90, -1.65, -0.10
        ], 4),

        # 停顿：模拟夹爪闭合
        ('pick_pause', [
            1.45, -0.05, -1.85, 1.90, -1.65, -0.10
        ], 1),

        # 抬起
        ('lift', [
            1.45, -0.38, -1.30, 1.45, -1.30, -0.10
        ], 4),

        # 高处转移到放置区域上方
        ('transfer_high', [
            0.55, -0.38, -1.30, 1.45, -1.30, -0.10
        ], 4),

        # 放置区域上方
        ('place_high', [
            0.42, -0.30, -1.45, 1.55, -1.35, -0.10
        ], 3),

        # 下降到放置位置
        ('place_low', [
            0.42, -0.02, -1.85, 1.90, -1.65, -0.10
        ], 4),

        # 停顿：模拟夹爪打开
        ('place_pause', [
            0.42, -0.02, -1.85, 1.90, -1.65, -0.10
        ], 1),

        # 抬起离开
        ('retreat', [
            0.42, -0.38, -1.30, 1.45, -1.30, -0.10
        ], 4),

        ('home_return', [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ], 4),
    ]

    for name, positions, duration in waypoints:
        ok = node.move_to(name, positions, duration_sec=duration)
        if not ok:
            node.get_logger().error(f'Stopping because {name} failed.')
            break

        if name == 'pick_pause':
            node.get_logger().info('--- Simulated gripper close / attach object ---')
            time.sleep(1.2)
        elif name == 'place_pause':
            node.get_logger().info('--- Simulated gripper open / detach object ---')
            time.sleep(1.2)
        else:
            time.sleep(0.4)

    node.get_logger().info('Pick sequence v3 finished.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
