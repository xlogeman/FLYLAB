import os
import launch_ros.actions
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

# VINS 双目链路: 传感输入 (/airsim/cam/left_cam|right_cam/image_raw +
# /airsim/imu/data + /airsim/gps) 由常驻传感层 sensors.launch.py 提供
# (地面站自动拉起; 命令行须先手动启动, 本 launch 不再内置传感节点),
# 不依赖官方 airsim_ros_pkgs wrapper

def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    # RVIZ2显示配置
    lesson8_rviz_path = os.path.join(pkg_share, 'rviz/vins_stereo/vins_stereo.rviz')
    lesson8_rviz_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', lesson8_rviz_path]
    )

    # GPS 降频 (常驻传感层 airsim_nav 50Hz → 1Hz, 备用输出, global_fusion 直用原频)
    gps_throttle_node = launch_ros.actions.Node(
            package='topic_tools',
            executable='throttle',
            name='gps_throttler',
            output='screen',
            arguments=[
                'messages',
                '/airsim/gps',                 # 输入话题
                '1.0',                         # 目标频率 1.0 Hz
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
            'world_enu',    # 父坐标系
            'world'         # 子坐标系
        ],
        output='screen'
    )

    # 启动 VINS 起飞联动开关 (flylab_flight 自有 C++ 节点, 默认双目模式)
    vins_switch_node = Node(
            package='flylab_flight',
            executable='vins_arming_switch',
            name='vins_arming_switch',
            output='screen')

    # 启动 vins_estimator 原始数据（绿色轨迹）
    # 配置取自 flylab_flight/configs/vins_stereo/ (内参 yaml 相对 config 文件所在目录解析, 需同目录)
    config_path = os.path.join(pkg_share, 'configs/vins_stereo/stereo_extrinsics.yaml')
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
                #('/gps', '/airsim/gps/throttled')
                ('/gps', '/airsim/gps')
            ]
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Create the launch description and populate
    ld.add_action(gps_throttle_node)
    ld.add_action(static_tf_map_to_world)
    ld.add_action(lesson8_rviz_node)
    ld.add_action(vins_estimator_node)
    ld.add_action(loop_fusion_node)
    ld.add_action(global_fusion_node)
    ld.add_action(vins_switch_node)
    
    return ld
