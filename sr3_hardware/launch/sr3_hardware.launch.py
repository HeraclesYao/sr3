import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.event_handlers import OnProcessStart
from launch.actions import TimerAction

def generate_launch_description():
    # 参数定义
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # 获取包路径
    description_pkg_path = get_package_share_directory('XMS3_R580_W4G3B1C_description')
    sr3_hardware_pkg_path = get_package_share_directory('sr3_hardware')
    
    # URDF文件路径 - 直接使用绝对路径
    urdf_file = os.path.join(description_pkg_path, 'urdf', 'XMS3_R580_W4G3B1C.urdf')
    
    # 硬件接口配置文件
    hardware_config = os.path.join(sr3_hardware_pkg_path, 'config', 'sr3_hardware.yaml')
    
    # 控制器配置文件
    controllers_config = os.path.join(
        sr3_hardware_pkg_path, 
        'config', 
        'ros2_controllers.yaml'
    )
        
    # 创建节点
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': Command(['cat ', urdf_file]),
            'use_sim_time': use_sim_time
        }]
    )
    
    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=[hardware_config, controllers_config],
        arguments=['--ros-args', '--log-level', 'debug']  # 改回info级别
    )
    
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )
    
    sr3_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='sr3_controller_spawner',
        arguments=['sr3_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )
    
    sr3_bridge_node = Node(
        package='sr3_bridge',
        executable='sr3_bridge.py',
        name='sr3_bridge',
        output='screen'
    )
    
    # 延迟启动控制器，确保控制器管理器已经启动
    delayed_joint_state_broadcaster = TimerAction(
        period=3.0,
        actions=[joint_state_broadcaster_spawner],
    )
    
    delayed_sr3_controller = TimerAction(
        period=5.0,
        actions=[sr3_controller_spawner],
    )
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'),
        
        robot_state_publisher_node,
        controller_manager_node,
        delayed_joint_state_broadcaster,
        delayed_sr3_controller,
        sr3_bridge_node,
    ])