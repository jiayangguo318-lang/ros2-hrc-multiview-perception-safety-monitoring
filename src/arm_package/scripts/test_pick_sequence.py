#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class PickSequenceTester(Node):
    def __init__(self):
        super().__init__('pick_sequence_tester')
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

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = [0.0] * 6
        point.time_from_start = Duration(sec=duration_sec, nanosec=0)

        goal_msg.trajectory.points.append(point)

        self.client.wait_for_server()

        send_goal_future = self.client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'Goal {name} rejected')
            return False

        self.get_logger().info(f'Goal {name} accepted')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        self.get_logger().info(
            f'Goal {name} finished with error_code: {result.error_code}'
        )

        return result.error_code == 0


def main():
    rclpy.init()
    node = PickSequenceTester()

    # joint order:
    # joint1, joint2, joint3, joint4, joint5, joint6

    waypoints = [
        ('home', [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ]),

        ('pre_grasp', [
            1.5953, -0.10, -1.70, 1.70, -1.50, -0.0965
        ]),

        ('grasp', [
            1.5953, 0.0863, -2.0402, 1.9596, -1.7349, -0.0965
        ]),

        ('lift', [
            1.5953, -0.10, -1.70, 1.70, -1.50, -0.0965
        ]),

        ('pre_place', [
            0.60, -0.10, -1.70, 1.70, -1.50, -0.0965
        ]),

        ('place', [
            0.60, 0.0863, -2.0402, 1.9596, -1.7349, -0.0965
        ]),

        ('retreat', [
            0.60, -0.10, -1.70, 1.70, -1.50, -0.0965
        ]),

        ('home_return', [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ]),
    ]

    for name, positions in waypoints:
        ok = node.move_to(name, positions, duration_sec=4)
        if not ok:
            node.get_logger().error(f'Stopping because {name} failed.')
            break

        if name == 'grasp':
            node.get_logger().info('--- Simulated gripper close / attach object ---')
            time.sleep(1.5)
        elif name == 'place':
            node.get_logger().info('--- Simulated gripper open / detach object ---')
            time.sleep(1.5)
        else:
            time.sleep(0.5)

    node.get_logger().info('Pick-and-place sequence test finished.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
