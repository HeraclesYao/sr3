import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    real_robot_urdf_file_name = 'urdf/robot_real.urdf'
    minic_robot_urdf_file_name = 'urdf/robot_minic.urdf'
    rviz_file_name = 'rviz/urdf.rviz'

    real_robot_urdf = os.path.join(
        get_package_share_directory('amit_robot_description'),
        real_robot_urdf_file_name)
    
    
    minic_robot_urdf = os.path.join(
        get_package_share_directory('amit_robot_description'),
        minic_robot_urdf_file_name)
    
    rviz = os.path.join(
        get_package_share_directory('amit_robot_description'),
        rviz_file_name)
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        Node(
            package='robot_state_publisher',
            node_executable='robot_state_publisher',
            name='robot_state_publisher_real_robot',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[real_robot_urdf],
            remappings=[
                ('/joint_states', '/robot_real/joint_states'),
                ('/robot_description', '/robot_real/robot_description'),
            ]),
        Node(
            package='robot_state_publisher',
            node_executable='robot_state_publisher',
            name='robot_state_publisher_minic_robot',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[minic_robot_urdf],
            remappings=[
                ('/joint_states', '/robot_minic/joint_states'),
                ('/robot_description', '/robot_minic/robot_description'),
            ]),
        Node(
            package='rviz2',
            node_executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=[rviz])
    ]
  )