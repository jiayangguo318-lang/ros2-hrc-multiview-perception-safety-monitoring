#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node

from moveit_msgs.msg import PlanningScene, CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class AddDemoScene(Node):
    def __init__(self):
        super().__init__('add_demo_scene')
        self.scene_pub = self.create_publisher(
            PlanningScene,
            '/planning_scene',
            10
        )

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

    def publish_scene(self):
        # 右前方：待抓取小方块
        pick_cube = self.make_box(
            'pick_cube',
            [0.06, 0.06, 0.06],
            [0.30, 0.25, 0.03]
        )

        # 左前方：放置区域，用一个薄板表示
        place_area = self.make_box(
            'place_area',
            [0.12, 0.12, 0.015],
            [0.30, -0.25, 0.0075]
        )

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(pick_cube)
        scene.world.collision_objects.append(place_area)

        self.get_logger().info('Publishing pick_cube and place_area...')

        for _ in range(10):
            self.scene_pub.publish(scene)
            time.sleep(0.2)

        self.get_logger().info('Demo scene published.')


def main():
    rclpy.init()
    node = AddDemoScene()
    time.sleep(1.0)
    node.publish_scene()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
