#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class GoToGraspHold(Node):
    def __init__(self):
        super().__init__('go_to_grasp_hold')
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )
        self.joint_names = [
            'joint1', 'joint2', 'joint3',
            'joint4', 'joint5', 'joint6'
        ]

    def move_to_grasp(self):
        positions = [
            1.5953,
            0.0863,
            -2.0402,
            1.9596,
            -1.7349,
            -0.0965
        ]

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = [0.0] * 6
        point.time_from_start = Duration(sec=4, nanosec=0)

        goal_msg.trajectory.points.append(point)

        self.client.wait_for_server()
        future = self.client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('grasp goal rejected')
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        self.get_logger().info('Reached grasp pose. Holding for 30 seconds...')
        time.sleep(30)


def main():
    rclpy.init()
    node = GoToGraspHold()
    node.move_to_grasp()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
