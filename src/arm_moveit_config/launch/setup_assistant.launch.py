from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_setup_assistant_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("general_arm", package_name="arm_moveit_config").planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"]).to_moveit_configs()
    return generate_setup_assistant_launch(moveit_config)
