from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('root', default_value='/root/flylab/flight_logs'),
        Node(package='flylab_diagnostics', executable='flight_recorder',
             output='screen', parameters=[{
                 'root': ParameterValue(LaunchConfiguration('root'), value_type=str)
             }]),
    ])
