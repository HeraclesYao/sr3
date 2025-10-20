from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "XMS3_R580_W4G3B1C", 
        package_name="sr3_moveit_config"
    ).planning_pipelines(
        pipelines=["ompl"]
    ).trajectory_execution(
        moveit_manage_controllers=True
    ).to_moveit_configs()
    
    return generate_move_group_launch(moveit_config)