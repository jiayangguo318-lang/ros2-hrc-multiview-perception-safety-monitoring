from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def load_robot_description(urdf_path, package_share):
    controller_config = os.path.join(
        package_share, "config", "ros2_controllers.yaml"
    )

    if not os.path.isfile(controller_config):
        raise FileNotFoundError(controller_config)

    with open(urdf_path, "r", encoding="utf-8") as f:
        description = f.read()

    marker = "$(find arm_package)/config/ros2_controllers.yaml"

    if description.count(marker) != 1:
        raise RuntimeError(
            f"Expected exactly one controller path marker in {urdf_path}"
        )

    return description.replace(marker, controller_config)



def generate_launch_description():

    pkg = get_package_share_directory("arm_package")

    urdf_path = os.path.join(
        pkg, "urdf", "6dof_general_arm_camera.urdf"
    )
    world_path = os.path.join(
        pkg, "worlds", "hrc_workcell.world"
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": load_robot_description(urdf_path, pkg),
                "use_sim_time": True
            }
        ]
    )

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("gazebo_ros"),
                "launch",
                "gazebo.launch.py"
            )
        ),
        launch_arguments={"world": world_path}.items()
    )

    # Spawn robot
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "arm",
            "-z", "0.0"
        ],
        output="screen"
    )

    # Controller 1: Joint State Broadcaster
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ],
        output="screen"
    )

    # Controller 2: Arm Position Controller
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager"
        ],
        output="screen"
    )

    # Start broadcaster after robot spawning
    start_joint_state = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_spawner]
        )
    )

    # Start arm controller after broadcaster
    start_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[arm_controller_spawner]
        )
    )

    # Ensure Gazebo can resolve model://arm_package/meshes/*
    gazebo_model_path = os.path.dirname(pkg)
    existing_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    if existing_path:
        gazebo_model_path += os.pathsep + existing_path

    set_gazebo_model_path = SetEnvironmentVariable(
        name="GAZEBO_MODEL_PATH",
        value=gazebo_model_path
    )

    return LaunchDescription([
        set_gazebo_model_path,
        gazebo,
        robot_state_publisher,
        start_joint_state,
        start_arm_controller,
        spawn_entity
    ])
