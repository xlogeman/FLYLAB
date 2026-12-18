import os
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

# sensors:=true (默认) 时随链路启动内置传感节点; 地面站常驻传感层
# (sensors.launch.py) 已在发布同一批话题, 故经地面站启动时注入
# sensors:=false 避免双实例重复发布


def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    declare_sensors = DeclareLaunchArgument(
            'sensors', default_value='true',
            description='是否启动内置传感节点 (地面站托管传感层时传 false)')

    # RVIZ2显示配置
    orb_slam3_rviz_path = os.path.join(pkg_share, 'rviz/orb_slam3/orb_slam3.rviz')
    orb_slam3_rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', orb_slam3_rviz_path],
        output='screen'
    )

    # AirSim 直连传感器节点 (可插拔): 双目灰度相机 + FLU IMU + 真值里程计,
    # 供 ORB-SLAM3 使用。airsim_odom 必须启动: 发布 world->base_link TF
    # (RViz Fixed Frame=world 依赖此 frame, 缺失则全部显示无法变换),
    # 并广播 /sim_clock_offset 统一相机/IMU 时间轴 (视觉惯性同步前提)
    airsim_camera = launch_ros.actions.Node(
        package='flylab_flight',
        executable='airsim_camera',
        name='airsim_camera_stereo',
        output='screen',
        condition=IfCondition(LaunchConfiguration('sensors')),
        parameters=[{'camera_names': 'left_cam,right_cam', 'grayscale': True}]
    )
    airsim_imu = launch_ros.actions.Node(
        package='flylab_flight',
        executable='airsim_imu',
        name='airsim_imu',
        output='screen',
        condition=IfCondition(LaunchConfiguration('sensors')),
        parameters=[{'period_ms': 5}]
    )
    airsim_odom = launch_ros.actions.Node(
        package='flylab_flight',
        executable='airsim_odom',
        name='airsim_odom',
        output='screen',
        condition=IfCondition(LaunchConfiguration('sensors')),
        parameters=[{'odom_period_ms': 10}]
    )

    # 启动 ORB SLAM3 双目+IMU
    # 词表在 ORB_SLAM3_FIXED/Vocabulary (orb_slam3 包内 vocabulary/ 只有未解压的 tar.gz)
    orb_vocab_path = "/root/flylab/ORB_SLAM3_FIXED/Vocabulary/ORBvoc.txt"
    orb_config_path = os.path.join(pkg_share, 'configs/orb_slam3/stereo-inertial.yaml')
    orbslam3_node = launch_ros.actions.Node(
        package='orbslam3',
        executable='stereo-inertial',
        name='orbslam3',
        output='screen',
        arguments=[
            orb_vocab_path,
            orb_config_path,
            'false'  # do_rectify: AirSim 理想平行双目无需预校正 (Pangolin 开关在节点源码里, 已置 false)
        ],
        remappings=[
            ('/camera/left', '/airsim/cam/left_cam/image_raw'),
            ('/camera/right', '/airsim/cam/right_cam/image_raw'),
            ('/imu', '/airsim/imu/data')
        ]
    )

    # Create the launch description and populate
    ld = LaunchDescription()
    ld.add_action(declare_sensors)
    ld.add_action(airsim_camera)
    ld.add_action(airsim_imu)
    ld.add_action(airsim_odom)
    ld.add_action(orb_slam3_rviz_node)
    ld.add_action(orbslam3_node)
    return ld
