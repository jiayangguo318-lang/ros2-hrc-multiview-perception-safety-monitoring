#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class PickSequenceWithObject(Node):
    def __init__(self):
        super().__init__('pick_sequence_with_object')

        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.scene_pub = self.create_publisher(
            PlanningScene,
            '/planning_scene',
            10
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

    def make_box(self, object_id, size, position):
        obj = CollisionObject()
        obj.id = object_id
        obj.header.frame_id = 'world'

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = size

        pose = Pose()
        pose.orientation.w = 1.0
        pose.position.x = position[0]
        pose.position.y = position[1]
        pose.position.z = position[2]

        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        return obj

    def publish_scene(self, scene, repeat=10):
        for _ in range(repeat):
            self.scene_pub.publish(scene)
            time.sleep(0.15)

    def add_demo_scene(self):
        pick_cube = self.make_box(
            'pick_cube',
            [0.06, 0.06, 0.06],
            [0.2519, 0.2748, 0.0432]
        )

        place_area = self.make_box(
            'place_area',
            [0.12, 0.12, 0.015],
            [0.2967, -0.2454, 0.0075]
        )

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(pick_cube)
        scene.world.collision_objects.append(place_area)

        self.get_logger().info('Adding pick_cube and place_area...')
        self.publish_scene(scene)

    def attach_cube(self):
        # Remove cube from world
        remove_world = CollisionObject()
        remove_world.id = 'pick_cube'
        remove_world.header.frame_id = 'world'
        remove_world.operation = CollisionObject.REMOVE

        # Attach cube to gripper_tool
        attached = AttachedCollisionObject()
        attached.link_name = 'gripper_tool'
        attached.touch_links = ['gripper_tool', 'link6']

        attached.object.id = 'pick_cube'
        attached.object.header.frame_id = 'gripper_tool'

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [0.06, 0.06, 0.06]

        pose = Pose()
        pose.orientation.w = 1.0

        # Relative pose to gripper_tool.
        # If the cube appears slightly off, we will tune this small offset later.
        # Relative pose of cube in gripper_tool frame.
        # Tuned visually so the cube appears between the gripper fingers.
        pose.position.x = 0.01
        pose.position.y = 0.03
        pose.position.z = 0.06

        attached.object.primitives.append(primitive)
        attached.object.primitive_poses.append(pose)
        attached.object.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.world.collision_objects.append(remove_world)
        scene.robot_state.attached_collision_objects.append(attached)

        self.get_logger().info('Attaching pick_cube to gripper_tool...')
        self.publish_scene(scene)

    def detach_cube(self):
        # Remove attached cube
        attached_remove = AttachedCollisionObject()
        attached_remove.link_name = 'gripper_tool'
        attached_remove.object.id = 'pick_cube'
        attached_remove.object.operation = CollisionObject.REMOVE

        # Add cube back to world on place area
        placed_cube = self.make_box(
            'pick_cube',
            [0.06, 0.06, 0.06],
            [0.2967, -0.2454, 0.0357]
        )

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached_remove)
        scene.world.collision_objects.append(placed_cube)

        self.get_logger().info('Detaching pick_cube onto place_area...')
        self.publish_scene(scene)


def main():
    rclpy.init()
    node = PickSequenceWithObject()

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

    lift_after_pick = [
        2.60, 0.18, 1.70, -0.75, 1.25, 0.90
    ]

    transfer_mid_low = [
        1.90, 0.08, 1.85, -0.65, 1.30, 1.40
    ]

    node.add_demo_scene()
    time.sleep(1.0)

    sequence = [
        ('home', home, 4),
        ('pick_high', pick_high, 4),
        ('pick_low', pick_low, 4),
    ]

    for name, positions, duration in sequence:
        if not node.move_to(name, positions, duration):
            node.destroy_node()
            rclpy.shutdown()
            return
        time.sleep(0.5)

    time.sleep(1.0)
    node.attach_cube()
    time.sleep(1.0)

    transfer_sequence = [
        ('lift_after_pick', lift_after_pick, 3),
        ('transfer_mid_low', transfer_mid_low, 4),
        ('move_to_place_high', place_high, 3),
        ('place_low', place_low, 4),
    ]

    for name, positions, duration in transfer_sequence:
        if not node.move_to(name, positions, duration):
            node.destroy_node()
            rclpy.shutdown()
            return
        time.sleep(0.5)

    time.sleep(1.0)
    node.detach_cube()
    time.sleep(1.0)

    finish_sequence = [
        ('retreat_from_place', place_high, 4),
        ('home_return', home, 5),
    ]

    for name, positions, duration in finish_sequence:
        if not node.move_to(name, positions, duration):
            break
        time.sleep(0.5)

    node.get_logger().info('Pick-and-place with object attachment finished.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
