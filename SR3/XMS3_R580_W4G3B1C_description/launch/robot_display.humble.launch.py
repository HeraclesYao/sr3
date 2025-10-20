from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    urdf_tutorial_path = get_package_share_path('XMS3_R580_W4G3B1C_description')
    default_rviz_config_path = urdf_tutorial_path / 'rviz/urdf.rviz'

    real_model_path = urdf_tutorial_path / 'urdf/XMS3_R580_W4G3B1C.urdf'


    gui_arg = DeclareLaunchArgument(name='gui', default_value='true', choices=['true', 'false'],
                                    description='Flag to enable joint_state_publisher_gui')
    rviz_arg = DeclareLaunchArgument(name='rvizconfig', default_value=str(default_rviz_config_path),
                                     description='Absolute path to rviz config file')

    real_model_arg = DeclareLaunchArgument(name='real_model', default_value=str(real_model_path),
                                      description='Absolute path to robot urdf file')
                                      
    real_robot_description = ParameterValue(Command(['xacro ', LaunchConfiguration('real_model')]),
                                       value_type=str)

    real_robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='real_robot_state_publisher_node',
        parameters=[{'robot_description': real_robot_description}]
        # remappings=[
        #         ('/joint_states', '//joint_states'),
        #         ('/robot_description', '/SR5/robot_description'),
        #     ],
    )


    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
    )

    return LaunchDescription([
        gui_arg,
        real_model_arg,
        rviz_arg,
        real_robot_state_publisher_node,
        rviz_node
    ])
