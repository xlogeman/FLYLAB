import os
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    # 依赖: 传感数据 (/airsim/cam/{left,right}_cam/image_raw + /airsim/imu)
    # 由常驻传感层 sensors.launch.py 提供 (地面站自动拉起; 命令行须先手动
    # 启动, 本 launch 不再内置传感节点)

    # RVIZ2显示配置
    openvins_msckf_rviz_path = os.path.join(pkg_share, 'rviz', 'openvins', 'openvins_msckf.rviz')
    openvins_msckf_rviz_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', openvins_msckf_rviz_path]
    )

    # OpenVINS MSCKF 估计器
    # 配置目录: flylab_flight/configs/openvins/
    #   estimator_config.yaml 中 relative_config_imu / relative_config_imucam
    #   为同目录相对路径, 只需传 estimator_config.yaml 的绝对路径
    default_config_path = os.path.join(
            pkg_share, 'configs', 'openvins', 'estimator_config.yaml')
    config_path = LaunchConfiguration('config_path')
    declare_config_path = DeclareLaunchArgument(
            'config_path', default_value=default_config_path,
            description='OpenVINS estimator_config.yaml 路径')

    run_subscribe_msckf = Node(
            package='ov_msckf',
            executable='run_subscribe_msckf',
            name='run_subscribe_msckf',
            output='screen',
            parameters=[{'config_path': config_path}])

    # VIO 输入门控桥接: bridge_vio 断桨门控 (降落停发/解锁恢复), 消费常驻
    # 传感层的双目灰度图 + IMU, 输出 /vio/* 供 OpenVINS 订阅
    bridge_vio = Node(
            package='flylab_flight',
            executable='bridge_vio',
            name='bridge_vio',
            output='screen')

    # Create the launch description and populate
    ld = LaunchDescription()

    # Create the launch description and populate
    ld.add_action(declare_config_path)
    ld.add_action(bridge_vio)
    ld.add_action(run_subscribe_msckf)
    ld.add_action(openvins_msckf_rviz_node)
    return ld
