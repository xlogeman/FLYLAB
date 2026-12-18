import os
import launch_ros.actions
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory

# 依赖: 传感数据 (/airsim/cam/{left,right}_cam/image_raw + /airsim/imu/data
# + world->base_link TF) 由常驻传感层 sensors.launch.py 提供 (地面站自动
# 拉起; 命令行须先手动启动, 本 launch 不再内置传感节点)


def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    # RVIZ2显示配置
    orb_slam3_rviz_path = os.path.join(pkg_share, 'rviz/orb_slam3/orb_slam3.rviz')
    orb_slam3_rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', orb_slam3_rviz_path],
        output='screen'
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
    ld.add_action(orb_slam3_rviz_node)
    ld.add_action(orbslam3_node)
    return ld
