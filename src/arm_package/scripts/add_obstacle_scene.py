#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class AddObstacleNode(Node):
    def __init__(self):
        super().__init__('add_obstacle_scene_node')

        self.client = self.create_client(
            ApplyPlanningScene,
            '/apply_planning_scene'
        )

        self.get_logger().info('Waiting for /apply_planning_scene service...')
        self.client.wait_for_service()
        self.get_logger().info('Service available.')

        self.add_obstacles()

    def make_box(self, object_id, size, x, y, z):
        obstacle = CollisionObject()
        obstacle.header.frame_id = 'world'
        obstacle.id = object_id

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = size

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0

        obstacle.primitives.append(box)
        obstacle.primitive_poses.append(pose)
        obstacle.operation = CollisionObject.ADD

        return obstacle

    def add_obstacles(self):
        scene = PlanningScene()
        scene.is_diff = True

        obstacle_1 = self.make_box(
            'obstacle_box',
            [0.12, 0.12, 0.30],
            0.35, 0.15, 0.15
        )

        obstacle_2 = self.make_box(
            'obstacle_box_2',
            [0.10, 0.10, 0.25],
            0.28, -0.18, 0.125
        )

        scene.world.collision_objects.append(obstacle_1)
        scene.world.collision_objects.append(obstacle_2)

        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None and future.result().success:
            self.get_logger().info('Two obstacle boxes added successfully.')
        else:
            self.get_logger().error('Failed to add obstacle boxes.')


def main(args=None):
    rclpy.init(args=args)
    node = AddObstacleNode()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
