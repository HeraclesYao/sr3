
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # 使用 MoveItConfigsBuilder 是现代化的推荐做法
    moveit_config = (
        MoveItConfigsBuilder("XMS3_R580_W4G3B1C", package_name="sr3_moveit_config")
        .robot_description(file_path="config/XMS3_R580_W4G3B1C.urdf.xacro")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    # MoveGroup 节点
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    # RViz 节点
    rviz_config_file = os.path.join(
        get_package_share_directory("sr3_moveit_config"),
        "config",
        "moveit.rviz",
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )

    # robot_state_publisher 节点
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description],
    )

    # --- 以下是新增的 ros2_control 相关节点 ---

    # 1. 加载 ros2_control 节点
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_config.robot_description,
            os.path.join(
                get_package_share_directory("sr3_moveit_config"),
                "config",
                "ros2_controllers.yaml", # <--- 指向第2步创建的控制器配置
            ),
        ],
        output="screen",
    )

    # 2. 加载并启动 joint_state_broadcaster
    spawn_jsb_controller = ExecuteProcess(
        cmd=["ros2 run controller_manager spawner joint_state_broadcaster --controller-manager /controller_manager"],
        shell=True,
        output="screen",
    )
    
    # 3. 加载并启动 joint_trajectory_controller
    spawn_jtc_controller = ExecuteProcess(
        cmd=["ros2 run controller_manager spawner sr3_controller --controller-manager /controller_manager"],
        shell=True,
        output="screen",
    )

    return LaunchDescription(
        [
            rviz_node,
            robot_state_publisher_node,
            move_group_node,
            ros2_control_node,
            spawn_jsb_controller,
            spawn_jtc_controller,
        ]
    )