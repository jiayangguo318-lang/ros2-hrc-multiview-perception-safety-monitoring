#!/usr/bin/env python3
import sys
import time
import rclpy
from rclpy.node import Node

from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class TestAttachOffset(Node):
    def __init__(self):
        super().__init__('test_attach_offset')
        self.scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)

    def publish_scene(self, scene, repeat=10):
        for _ in range(repeat):
            self.scene_pub.publish(scene)
            time.sleep(0.15)

    def clear_attached_cube(self):
        attached_remove = AttachedCollisionObject()
        attached_remove.link_name = 'gripper_tool'
        attached_remove.object.id = 'pick_cube'
        attached_remove.object.operation = CollisionObject.REMOVE

        world_remove = CollisionObject()
        world_remove.id = 'pick_cube'
        world_remove.header.frame_id = 'world'
        world_remove.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached_remove)
        scene.world.collision_objects.append(world_remove)

        self.publish_scene(scene, repeat=5)

    def attach_cube(self, x, y, z):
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
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z

        attached.object.primitives.append(primitive)
        attached.object.primitive_poses.append(pose)
        attached.object.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached)

        self.get_logger().info(f'Attach cube offset: x={x}, y={y}, z={z}')
        self.publish_scene(scene, repeat=10)


def main():
    if len(sys.argv) != 4:
        print("Usage: python3 test_attach_offset.py x y z")
        print("Example: python3 test_attach_offset.py 0.08 0.04 0.00")
        return

    x = float(sys.argv[1])
    y = float(sys.argv[2])
    z = float(sys.argv[3])

    rclpy.init()
    node = TestAttachOffset()
    time.sleep(0.5)

    node.clear_attached_cube()
    time.sleep(0.5)
    node.attach_cube(x, y, z)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
