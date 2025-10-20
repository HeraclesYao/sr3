from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # SR3桥接节点
        Node(
            package='sr3_bridge',
            executable='sr3_bridge.py',
            name='sr3_bridge',
            output='screen',
            parameters=[{
                # 可以在这里添加参数配置
            }]
        ),
    ])