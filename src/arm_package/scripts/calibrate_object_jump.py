#!/usr/bin/env python3
import math
import re
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import tf2_ros


class CalibrateObjectJump(Node):
    def __init__(self):
        super().__init__('calibrate_object_jump')

        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.joint_names = [
            'joint1', 'joint2', 'joint3',
            'joint4', 'joint5', 'joint6'
        ]

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 这是你刚刚调好的 attach offset
        self.offset = [0.01, 0.03, 0.06]

    def move_to(self, name, positions, duration_sec=4):
        self.get_logger().info(f'===== Moving to {name} =====')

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
            self.get_logger().error(f'{name} rejected')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        self.get_logger().info(f'{name} finished with error_code: {result.error_code}')
        return result.error_code == 0

    def rotate_vector_by_quaternion(self, v, q):
        # q = [x, y, z, w]
        qx, qy, qz, qw = q
        vx, vy, vz = v

        # t = 2 * cross(q_xyz, v)
        tx = 2.0 * (qy * vz - qz * vy)
        ty = 2.0 * (qz * vx - qx * vz)
        tz = 2.0 * (qx * vy - qy * vx)

        # v' = v + qw * t + cross(q_xyz, t)
        rx = vx + qw * tx + (qy * tz - qz * ty)
        ry = vy + qw * ty + (qz * tx - qx * tz)
        rz = vz + qw * tz + (qx * ty - qy * tx)

        return [rx, ry, rz]

    def get_attached_cube_world_position(self, label):
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.2)

        tf = self.tf_buffer.lookup_transform(
            'world',
            'gripper_tool',
            rclpy.time.Time()
        )

        t = tf.transform.translation
        q = tf.transform.rotation

        rotated_offset = self.rotate_vector_by_quaternion(
            self.offset,
            [q.x, q.y, q.z, q.w]
        )

        world_pos = [
            t.x + rotated_offset[0],
            t.y + rotated_offset[1],
            t.z + rotated_offset[2],
        ]

        self.get_logger().info(
            f'{label} cube world position: '
            f'x={world_pos[0]:.4f}, y={world_pos[1]:.4f}, z={world_pos[2]:.4f}'
        )

        return world_pos


def fmt(pos):
    return f"[{pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f}]"


def patch_script(pick_pos, place_pos):
    path = Path("src/arm_package/scripts/pick_sequence_with_object.py")
    text = path.read_text()

    # 改 add_demo_scene 里的 pick_cube 初始位置
    text = re.sub(
        r"(pick_cube = self\.make_box\(\s*'pick_cube',\s*\[0\.06, 0\.06, 0\.06\],\s*)\[[^\]]+\]",
        r"\1" + fmt(pick_pos),
        text,
        count=1,
        flags=re.MULTILINE
    )

    # 改 place_area 位置，让放置板移动到释放点下面
    place_area_pos = [place_pos[0], place_pos[1], 0.0075]
    text = re.sub(
        r"(place_area = self\.make_box\(\s*'place_area',\s*\[0\.12, 0\.12, 0\.015\],\s*)\[[^\]]+\]",
        r"\1" + fmt(place_area_pos),
        text,
        count=1,
        flags=re.MULTILINE
    )

    # 改 detach_cube 里释放后的 cube world 位置
    text = re.sub(
        r"(placed_cube = self\.make_box\(\s*'pick_cube',\s*\[0\.06, 0\.06, 0\.06\],\s*)\[[^\]]+\]",
        r"\1" + fmt(place_pos),
        text,
        count=1,
        flags=re.MULTILINE
    )

    path.write_text(text)

    print("Patched pick_sequence_with_object.py")
    print("pick_cube initial position:", fmt(pick_pos))
    print("place_area position:", fmt(place_area_pos))
    print("placed_cube final position:", fmt(place_pos))


def main():
    rclpy.init()
    node = CalibrateObjectJump()

    pick_low = [
        2.5522, 0.3062, 2.3014, -0.8812, 1.7000, 0.4000
    ]

    place_low = [
        1.2286, 0.2957, 2.4124, -1.1447, 1.3717, 1.9825
    ]

    node.move_to('pick_low', pick_low, duration_sec=4)
    time.sleep(1.0)
    pick_pos = node.get_attached_cube_world_position('PICK_LOW')

    node.move_to('place_low', place_low, duration_sec=4)
    time.sleep(1.0)
    place_pos = node.get_attached_cube_world_position('PLACE_LOW')

    patch_script(pick_pos, place_pos)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
