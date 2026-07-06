from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('arm_package')
    urdf_path = os.path.join(pkg_dir, 'urdf', '6dof_general_arm.SLDASM.urdf')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        arguments=[urdf_path],
        output='screen'
    )
    return LaunchDescription([robot_state_publisher])
