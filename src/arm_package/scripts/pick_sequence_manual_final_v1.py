#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class PickSequenceManual(Node):
    def __init__(self):
        super().__init__('pick_sequence_manual')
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
    node = PickSequenceManual()

    home = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    pick_high = [
        2.7311, 0.0606, 0.3996, -0.3028, 0.4797, 1.2358
    ]

    pick_low = [
        2.5522, 0.3062, 2.3014, -0.8812, 1.7000, 0.4000
    ]

    place_high = [
        1.3193, -0.1490, 2.0694, -0.3875, 1.4079, 1.9793
    ]

    place_low = [
        1.2286, 0.2957, 2.4124, -1.1447, 1.3717, 1.9825
    ]

    waypoints = [
        ('home', home, 4),

        ('pick_high', pick_high, 4),
        ('pick_low', pick_low, 4),

        # Simulated grasp
        ('pick_pause', pick_low, 1),

        # Lower lift after grasp: avoid raising the arm too high
        ('lift_after_pick', [
            2.60, 0.18, 1.70, -0.75, 1.25, 0.90
        ], 3),

        # Lower transfer from pick side to place side
        ('transfer_mid_low', [
            1.90, 0.08, 1.85, -0.65, 1.30, 1.40
        ], 4),

        ('move_to_place_high', place_high, 3),
        ('place_low', place_low, 4),

        # Simulated release
        ('place_pause', place_low, 1),

        ('retreat_from_place', place_high, 4),
        ('home_return', home, 5),
    ]

    for name, positions, duration in waypoints:
        ok = node.move_to(name, positions, duration_sec=duration)
        if not ok:
            node.get_logger().error(f'Stopping because {name} failed.')
            break

        if name == 'pick_pause':
            node.get_logger().info('--- Simulated gripper close / attach object ---')
            time.sleep(1.5)
        elif name == 'place_pause':
            node.get_logger().info('--- Simulated gripper open / detach object ---')
            time.sleep(1.5)
        else:
            time.sleep(0.5)

    node.get_logger().info('Manual pick-and-place sequence finished.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
