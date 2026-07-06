from launch import LaunchDescription
from launch_ros.actions import Node
import os

# 固定正确绝对路径
mesh_root = "/home/ubuntu2204/Desktop/arm_ws/src/arm_package/meshes/"
urdf_path = "/home/ubuntu2204/Desktop/arm_ws/src/arm_package/urdf/6dof_general_arm.SLDASM.urdf"

def generate_launch_description():
    # 读取原始URDF文本
    with open(urdf_path, 'r') as f:
        urdf_raw = f.read()
    # 在launch层面全局替换错误路径，覆盖URDF内部错误
    urdf_fixed = urdf_raw.replace("/home/u/", "/home/ubuntu2204/")

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": urdf_fixed}]
        ),
        Node(
            package="rviz2",
            executable="rviz2"
        )
    ])
