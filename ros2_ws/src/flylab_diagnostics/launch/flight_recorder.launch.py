import os
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    topic = '/flylab/diagnostics/collision_' + str(os.getpid())
    enabled = LaunchConfiguration('collision')
    return LaunchDescription([
        DeclareLaunchArgument('collision', default_value='false',
                              description='Consume and clear AirSim collision flag'),
        DeclareLaunchArgument('vehicle', default_value='PX4'),
        DeclareLaunchArgument('host', default_value=os.getenv('PX4_SIM_HOST_ADDR') or '127.0.0.1'),
        DeclareLaunchArgument('port', default_value='41451'),
        Node(package='flylab_diagnostics', executable='collision_reader.py',
             output='screen', condition=IfCondition(enabled),
             arguments=[topic, LaunchConfiguration('host'), LaunchConfiguration('port'),
                        LaunchConfiguration('vehicle')]),
        DeclareLaunchArgument('root', default_value='/root/flylab/flight_logs'),
        DeclareLaunchArgument('archive', default_value='true'),
        DeclareLaunchArgument('cloud_topics', default_value='off',
                              description='Comma-separated PointCloud2 health topics or off'),
        DeclareLaunchArgument('algorithm_archive', default_value='off', choices=['off', 'super']),
        DeclareLaunchArgument('project', default_value='/root/flylab'),
        DeclareLaunchArgument('settings', default_value='auto'),
        DeclareLaunchArgument('cmd_stale_ms', default_value='200.0'),
        Node(package='flylab_diagnostics', executable='flight_recorder',
             output='screen', parameters=[{
                 'root': ParameterValue(LaunchConfiguration('root'), value_type=str),
                 'collision': ParameterValue(enabled, value_type=bool),
                 'collision_topic': topic,
                 'archive': ParameterValue(LaunchConfiguration('archive'), value_type=bool),
                 'cloud_topics': ParameterValue(LaunchConfiguration('cloud_topics'), value_type=str),
                 'algorithm_archive': ParameterValue(LaunchConfiguration('algorithm_archive'), value_type=str),
                 'project': ParameterValue(LaunchConfiguration('project'), value_type=str),
                 'settings': ParameterValue(LaunchConfiguration('settings'), value_type=str),
                 'vehicle': ParameterValue(LaunchConfiguration('vehicle'), value_type=str),
                 'cmd_stale_ms': ParameterValue(LaunchConfiguration('cmd_stale_ms'), value_type=float)
             }]),
    ])
