#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node

from moveit_msgs.msg import PlanningScene, CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class AddPickCube(Node):
    def __init__(self):
        super().__init__('add_pick_cube')
        self.scene_pub = self.create_publisher(
            PlanningScene,
            '/planning_scene',
            10
        )

    def add_cube(self):
        cube = CollisionObject()
        cube.id = 'pick_cube'
        cube.header.frame_id = 'world'

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [0.06, 0.06, 0.06]

        pose = Pose()
        pose.orientation.w = 1.0

        # cube position in world frame
        pose.position.x = 0.30
        pose.position.y = 0.25
        pose.position.z = 0.03

        cube.primitives.append(primitive)
        cube.primitive_poses.append(pose)
        cube.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(cube)

        self.get_logger().info('Publishing pick_cube to planning scene...')

        for _ in range(10):
            self.scene_pub.publish(scene)
            time.sleep(0.2)

        self.get_logger().info('pick_cube published.')


def main():
    rclpy.init()
    node = AddPickCube()
    time.sleep(1.0)
    node.add_cube()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
