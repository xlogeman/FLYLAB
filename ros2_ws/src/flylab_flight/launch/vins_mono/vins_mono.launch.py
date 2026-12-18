import os
import launch
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

# VINS 单目链路: 传感输入统一走 flylab_flight 自研节点
# (/airsim/cam/left_cam/image_raw + /airsim/imu/data + /airsim/gps),
# 不再依赖官方 airsim_ros_pkgs wrapper
#
# sensors:=true (默认) 时随链路启动内置传感节点; 地面站常驻传感层
# (sensors.launch.py) 已在发布同一批话题, 故经地面站启动时注入
# sensors:=false 避免双实例重复发布

def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    declare_sensors = DeclareLaunchArgument(
            'sensors', default_value='true',
            description='是否启动内置传感节点 (地面站托管传感层时传 false)')

    # RVIZ2显示配置
    vins_mono_rviz_path = os.path.join(pkg_share, 'rviz/vins_mono/vins_mono.rviz')
    vins_mono_rviz_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', vins_mono_rviz_path]
    )

    # 自研 AirSim 直连传感节点 (统一话题): 左相机 (Scene) / IMU (FLU 200Hz) /
    # 低频导航 (GPS 50Hz, 供 global_fusion GPS 融合)
    airsim_camera_node = launch_ros.actions.Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_mono',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'camera_names': 'left_cam', 'image_type': 0}],
    )
    airsim_imu_node = launch_ros.actions.Node(
            package='flylab_flight',
            executable='airsim_imu',
            name='airsim_imu',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'period_ms': 5}],
    )
    airsim_nav_node = launch_ros.actions.Node(
            package='flylab_flight',
            executable='airsim_nav',
            name='airsim_nav',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'period_ms': 20}],
    )

    # GPS 降频 (自研 airsim_nav 50Hz → 5Hz, VINS global_fusion 按低频消费)
    gps_throttle_node = launch_ros.actions.Node(
            package='topic_tools',
            executable='throttle',
            name='gps_throttler',
            output='screen',
            arguments=[
                'messages',
                '/airsim/gps',                 # 输入话题
                '5.0',                         # 目标频率 1.0 ~ 10.0 Hz
                '/airsim/gps/throttled'        # 输出话题
            ]
    )
    
    # map to world
    static_tf_map_to_world = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_to_world',
        arguments=[
            '0', '0', '0',  # x y z 平移量（米）
            '0', '0', '0',  # roll pitch yaw 旋转量（弧度）
            'world',        # 父坐标系
            'map'           # 子坐标系
        ],
        output='screen'
    )

    # 启动 vins_estimator 原始数据（绿色轨迹）
    # VINS 单目+IMU 配置随 flylab_flight 包分发（configs/vins_mono/，含相机内参 cam0_mei.yaml）
    # AirSim 端参数用 configs/vins_mono/settings.json（复制到 Windows 的 Documents/AirSim/ 下）
    config_path = os.path.join(pkg_share, 'configs/vins_mono/euroc_mono_imu_config.yaml')
    vins_estimator_node = launch_ros.actions.Node(
            package='vins_fusion',
            executable='vins_node',
            name='vins_estimator',
            namespace='vins_estimator',
            output='screen',
            parameters=[{'config_file': config_path}],
            arguments=[config_path]
    )

    # 启动 loop_fusion 回环检测（红色轨迹）
    loop_fusion_node = launch_ros.actions.Node(
            package='loop_fusion',
            executable='loop_fusion_node',
            name='loop_fusion',
            namespace='loop_fusion',
            output='screen',
            parameters=[{'config_file': config_path}],
            arguments=[config_path]
    )

    # 启动 global_fusion GPS融合（白色轨迹）
    global_fusion_node = launch_ros.actions.Node(
        package='global_fusion',
        executable='global_fusion_node',
        name='global_fusion',
        namespace='global_fusion',
        output='screen',
        parameters=[
            {'gps_type': 0}  # 0: GPS数据是经纬度(NavSatFix), 1: 已经是XY坐标
        ],
        remappings=[
            ('/gps', '/airsim/gps/throttled')
        ]
    )

    # VINS 起飞联动开关: 监听 arming 状态, 起飞时开 IMU/相机并重启 VINS, 降落时关闭
    # use_stereo=False → 单目模式, 起飞时相机开关发 false(=单目左相机), 不会被误切到双目
    vins_switch_node = Node(
        package='flylab_flight',
        executable='vins_arming_switch',
        name='vins_arming_switch',
        output='screen',
        parameters=[{'use_stereo': False}]
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Create the launch description and populate
    ld.add_action(declare_sensors)
    ld.add_action(airsim_camera_node)
    ld.add_action(airsim_imu_node)
    ld.add_action(airsim_nav_node)
    ld.add_action(gps_throttle_node)
    ld.add_action(static_tf_map_to_world)
    ld.add_action(vins_mono_rviz_node)
    ld.add_action(vins_estimator_node)
    ld.add_action(loop_fusion_node)
    ld.add_action(global_fusion_node)
    ld.add_action(vins_switch_node)
    
    return ld
