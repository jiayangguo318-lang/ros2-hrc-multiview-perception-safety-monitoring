from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory("arm_package")
    urdf_file = os.path.join(pkg, "urdf", "6dof_general_arm.SLDASM.urdf")
    with open(urdf_file, "r") as f:
        robot_desc = f.read()

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc}]
    )
    return LaunchDescription([rsp])
