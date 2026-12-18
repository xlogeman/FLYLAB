# depth_mapping —— 深度图→点云→octomap 占据地图 完整建图链路（移植自原课程 lesson4）
# 传感输入统一走 flylab_flight 自研节点 (/airsim/cam/... + /airsim/odom),
# 不再依赖官方 airsim_ros_pkgs wrapper
import os
import launch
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
    rviz_path = os.path.join(pkg_share, 'rviz/mapping/depth_mapping.rviz')
    lensson4_rviz_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='depth_rviz2',
            arguments=['-d', rviz_path]
    )

	# 将深度摄像头的信息转换为点云信息，再将点云信息发送给octomap_server
    # 输入统一走自研传感节点: airsim_camera 深度相机 (32FC1 米) + camera_info,
    # 静态 TF 由 airsim_camera 广播 (base_link -> PX4/depth_cam_body/_optical),
    # world -> base_link 动态 TF 与 /sim_clock_offset 时钟基准由 airsim_odom 提供
    lensson4_depth_image_proc_node = launch_ros.actions.Node(
            package='depth_image_proc',
            executable='point_cloud_xyz_node',
            name='depth_to_cloud',
            remappings=[
                ('image_rect', '/airsim/cam/depth_cam/image_raw'),
                ('camera_info', '/airsim/cam/depth_cam/camera_info'),
                ('points', '/depth_camera/pointers')
            ]
    )

    # 用上面depth_image_proc转换出的点云信息生成为地图
    lensson4_octomap_server_node = launch_ros.actions.Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            parameters=[
                {'frame_id': 'world'},                       # 地图坐标系 (官方版 ENU)
                {'base_frame_id': 'PX4/depth_cam_optical'},  # 备选: PX4/depth_cam_body, PX4/depth_cam_body/static
                {'resolution': 0.25},
                {'compress_map': False},                     # 压缩减网络传输但增 CPU (分布式协同用)
                {'ground_filter': False},                    # 关地面过滤, 用 point_cloud_max_z 代替
                {'ground_filter.distance': 0.05},
                {'ground_filter.plane_distance': 0.06},
                {'sensor_model.max_range': 25.0},            # 深度摄像头能力上限
                {'publish_free_space': False},               # 发布空闲体, 避障逻辑会使用
                {'use_height_map': True},
                {'dynamic': False},                          # 关动态边界, 超出 point_cloud_* 边界的点丢弃
                {'point_cloud_max_x': 200.0},
                {'point_cloud_min_x': -200.0},
                {'point_cloud_max_y': 200.0},
                {'point_cloud_min_y': -200.0},
                {'point_cloud_max_z': 50.0},                 # ENU: 0.17~50m 高于起飞点 (原 NED: -50~-0.17)
                {'point_cloud_min_z': 0.17},
                {'occupancy_max_z': 50.0},
                {'occupancy_min_z': 0.17},
                {'min_x_size': 0.0},
                {'min_y_size': 0.0},
                {'latch': False}                             # 非静态地图, 增量更新更快
            ],
            remappings=[
                ('cloud_in', '/depth_camera/pointers')  # 输入点云话题重映射
            ]
    )

	# 启动自研 AirSim 直连传感节点 (统一话题: /airsim/cam/... /airsim/odom):
    # 深度相机 (image_type=1 DepthPlanar, 附 camera_info + 安装静态 TF) 与
    # 真值里程计 (TF world->base_link + 各传感节点共享时钟基准, 必须启动,
    # 否则相机时间轴自校准漂移且 octomap 缺 TF 无法落图)
    airsim_camera_node = launch_ros.actions.Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_depth',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'camera_names': 'depth_cam', 'image_type': 1}],
    )
    airsim_odom_node = launch_ros.actions.Node(
            package='flylab_flight',
            executable='airsim_odom',
            name='airsim_odom',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'odom_period_ms': 10}],
    )

    ld = LaunchDescription()
    ld.add_action(declare_sensors)
    ld.add_action(airsim_camera_node)
    ld.add_action(airsim_odom_node)
    ld.add_action(lensson4_depth_image_proc_node)
    ld.add_action(lensson4_octomap_server_node)
    ld.add_action(lensson4_rviz_node)
    return ld
