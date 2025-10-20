import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 参数定义
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    use_moveit = LaunchConfiguration('use_moveit', default='true')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz for visualization'),
        
        DeclareLaunchArgument(
            'use_moveit',
            default_value='true',
            description='Launch MoveIt for motion planning'),
        
        # 启动硬件接口
        IncludeLaunchDescription(
            PathJoinSubstitution([
                FindPackageShare('sr3_hardware'),
                'launch',
                'sr3_hardware.launch.py'
            ])
        ),
        
        # 启动SR3桥接节点 - 新增
        Node(
            package='sr3_bridge',
            executable='sr3_bridge.py',
            name='sr3_bridge',
            output='screen',
            parameters=[{
                # 可以在这里添加参数配置
            }]
        ),
        
        # 启动MoveIt（如果启用）
        IncludeLaunchDescription(
            PathJoinSubstitution([
                FindPackageShare('sr3_moveit_config'),
                'launch',
                'move_group.launch.py'
            ]),
            condition=IfCondition(use_moveit)
        ),
        
        # 启动RViz（如果启用）
        IncludeLaunchDescription(
            PathJoinSubstitution([
                FindPackageShare('sr3_moveit_config'),
                'launch',
                'moveit_rviz.launch.py'
            ]),
            condition=IfCondition(use_rviz)
        ),
    ])