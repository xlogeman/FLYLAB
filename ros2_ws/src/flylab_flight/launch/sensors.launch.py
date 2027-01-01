# sensors —— 常驻传感层 launch (算法无关, 供地面站托管)
#
# 目的: 把 /airsim/* 传感桥节点的生命周期从各算法链路中独立出来, 由地面站
#       (或命令行) 一键常驻拉起。传感层运行期间话题数据持续发布, 算法链路
#       (各算法 launch, 已不内置传感节点) 启动后直接订阅现成话题, 即启即用;
#       未启动算法时 GCS 也可据此监视各传感器心跳。
#
# 用法 (需先启动 PX4 SITL + Windows 端 UE, 且 source env.sh 拿到 PX4_SIM_HOST_ADDR):
#   ros2 launch flylab_flight sensors.launch.py              # 全部传感器
#   ros2 launch flylab_flight sensors.launch.py lidar:=false # 关雷达 (省 UE 采集压力)
#   ros2 launch flylab_flight sensors.launch.py scene:=false # 只留深度+IMU+odom
#
# 注意: 各算法/避障链路 launch 已不再内置传感节点, 传感数据统一由本文件
#       提供 —— 经地面站跑链路会自动拉起本文件; 命令行直接跑链路 launch
#       前须先手动启动本文件, 否则算法节点空等 /airsim/* 数据。
#
# 话题速查 (与 test_sensors.launch.py 一致, 见其头注):
#   /airsim/cam/<相机名>/image_raw   场景图 mono8 (grayscale 默认开, ORB-SLAM3
#                                    要求 mono8; VINS 自转 mono8, GCS 显示走
#                                    直连 RPC 不经此话题) / front_cam 彩色 bgr8
#                                    + yopo_cam 深度 (YOPO) / depth_cam,ego_cam
#                                    深度 32FC1 米 (DepthPlanar, z 深度)
#   /airsim/cam/<相机名>/camera_info 针孔内参 (FOV+分辨率)
#   /airsim/imu/data                 IMU FLU 200Hz (/data_raw 为 FRD 原生)
#   /airsim/odom                     真值里程计 ENU 100Hz + TF world->base_link
#                                    + /sim_clock_offset 共享时钟基准广播
#   /airsim/lidar/points_raw         原始点云 (传感器系 NED)
#   /airsim/gps /airsim/baro /airsim/mag   导航传感器 50Hz
#
# 场景相机与深度相机是两个 airsim_camera 实例 (image_type 对节点内所有相机
# 生效, 无法合一); 两者分别打包一次 simGetImages RPC, 各自硬件同步。
#
# 雷达参数须与 UE 端 settings.json 的 Lidar1 一致 (GPU 雷达/通道数/转速)。
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ---- 可插拔开关 (全开默认; 不用的关掉减小 UE 端采集压力) ----
    declare_scene = DeclareLaunchArgument(
            'scene', default_value='true',
            description='场景相机 (left_cam,right_cam, Scene mono8)')
    declare_depth = DeclareLaunchArgument(
            'depth', default_value='true',
            description='深度相机 (depth_cam, DepthPlanar 32FC1 米, 感知建图用)')
    declare_ego_depth = DeclareLaunchArgument(
            'ego_depth', default_value='true',
            description='EGO 避障深度相机 (ego_cam, DepthPlanar 32FC1 米)')
    declare_yopo = DeclareLaunchArgument(
            'yopo', default_value='true',
            description='YOPO 前视相机 (front_cam 彩色 bgr8 + yopo_cam 深度)')
    declare_uast = DeclareLaunchArgument(
            'uast', default_value='true',
            description='UAST 跟踪相机 (uast_cam 彩色 bgr8 + DepthPlanar 深度)')
    declare_imu = DeclareLaunchArgument(
            'imu', default_value='true',
            description='IMU 采集节点 (200Hz)')
    declare_odom = DeclareLaunchArgument(
            'odom', default_value='true',
            description='真值里程计节点 (100Hz + TF + 时钟基准广播)')
    declare_lidar = DeclareLaunchArgument(
            'lidar', default_value='true',
            description='LiDAR 采集节点')
    declare_nav = DeclareLaunchArgument(
            'nav', default_value='true',
            description='GPS/气压计/磁力计节点 (50Hz)')

    # ---- 场景相机 (VINS 单目只订 left_cam, 双目/ORB 用双相机, 单例超集) ----
    # grayscale 默认开: ORB-SLAM3 的 cv_bridge 不转码, 必须 mono8; VINS 与
    # GCS 显示均不受影响 (前者自转 mono8, 后者走直连 RPC)
    airsim_camera_scene = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_scene',
            output='screen',
            condition=IfCondition(LaunchConfiguration('scene')),
            parameters=[{'camera_names': 'left_cam,right_cam',
                         'image_type': 0,
                         'grayscale': True,
                         'period_ms': 33}])

    # ---- 深度相机 (感知建图 octomap 消费, 附 camera_info + 安装静态 TF) ----
    # ImageType 1 = DepthPlanar (z 深度): point_cloud_xyz/EGO grid_map 均按
    # 标准针孔 z 深度反投影, 语义必须匹配; YOPO 的射线距离需求走独立 yopo_cam
    # (深度类型由 airsim_camera 的 RPC 请求决定, settings.json 的 CaptureSettings
    #  只需有对应 ImageType 条目给出分辨率/FOV, 否则掉回 CameraDefaults)
    airsim_camera_depth = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_depth',
            output='screen',
            condition=IfCondition(LaunchConfiguration('depth')),
            parameters=[{'camera_names': 'depth_cam',
                         'image_type': 1,
                         'period_ms': 33}])

    # ---- EGO 避障深度相机 (ego_cam, DepthPlanar, 独立于建图链路) ----
    airsim_camera_ego_depth = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_ego_depth',
            output='screen',
            condition=IfCondition(LaunchConfiguration('ego_depth')),
            parameters=[{'camera_names': 'ego_cam',
                         'image_type': 1,
                         'period_ms': 33}])

    # ---- YOPO 前视相机 (front_cam 彩色 + yopo_cam 深度; 现有 scene 实例只出
    #      mono8 供 ORB/VINS, YOPO 网络需要彩色; 深度用 DepthPerspective 与
    #      训练语义一致, 与建图/EGO 的 z 深度相独立) ----
    airsim_camera_yopo_rgb = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_yopo_rgb',
            output='screen',
            condition=IfCondition(LaunchConfiguration('yopo')),
            parameters=[{'camera_names': 'front_cam',
                         'image_type': 0,
                         'grayscale': False,
                         'period_ms': 33}])
    airsim_camera_yopo_depth = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_yopo_depth',
            output='screen',
            condition=IfCondition(LaunchConfiguration('yopo')),
            parameters=[{'camera_names': 'yopo_cam',
                         'image_type': 2,
                         'period_ms': 33}])

    # ---- UAST 跟踪相机 (uast_cam 彩色 + DepthPlanar z 深度) ----
    # UAST 网络按针孔 z 深度反投影 (y=(u-cu)*d/fx), 语义必须用 DepthPlanar;
    # RGB 供 YOLO 实例分割生成目标掩膜, 与深度同相机同分辨率 (640x360/90°)
    # 像素级对齐, 无需外参标定
    airsim_camera_uast_rgb = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_uast_rgb',
            output='screen',
            condition=IfCondition(LaunchConfiguration('uast')),
            parameters=[{'camera_names': 'uast_cam',
                         'image_type': 0,
                         'grayscale': False,
                         'period_ms': 33}])
    airsim_camera_uast_depth = Node(
            package='flylab_flight',
            executable='airsim_camera',
            name='airsim_camera_uast_depth',
            output='screen',
            condition=IfCondition(LaunchConfiguration('uast')),
            parameters=[{'camera_names': 'uast_cam',
                         'image_type': 1,
                         'period_ms': 33}],
            # 彩色/深度实例话题名按相机名生成, 同名相机两实例默认会混发
            # bgr8 与 32FC1 到同一话题 (cv_bridge 固定 encoding 必报错), 故
            # 深度实例改发独立话题
            remappings=[('/airsim/cam/uast_cam/image_raw',
                         '/airsim/cam/uast_cam/depth_image'),
                        ('/airsim/cam/uast_cam/camera_info',
                         '/airsim/cam/uast_cam/depth_camera_info')])

    # ---- IMU (200Hz, FLU 标准话题) ----
    airsim_imu = Node(
            package='flylab_flight',
            executable='airsim_imu',
            name='airsim_imu',
            output='screen',
            condition=IfCondition(LaunchConfiguration('imu')),
            parameters=[{'period_ms': 5}])

    # ---- 真值里程计 + world->base_link TF + /sim_clock_offset 时钟基准 ----
    # 算法链路共用: 相机/雷达节点锁此基准对齐时间轴 (EMA 自校准会吸收各自
    # RPC 轮询延迟, 轴间错位数百 ms, 详见 airsim_common.hpp SimClockSync)
    airsim_odom = Node(
            package='flylab_flight',
            executable='airsim_odom',
            name='airsim_odom',
            output='screen',
            condition=IfCondition(LaunchConfiguration('odom')),
            parameters=[{'odom_period_ms': 10,
                         'enable_tf': True}])

    # ---- LiDAR (参数必须与 UE 端 settings.json 的 Lidar1 一致) ----
    # lidar_period_ms=25: SUPER 避障链路同款 (缩小帧龄抖动 0~100ms -> 0~25ms);
    # FAST-LIO 原链路用 50 也兼容 (每圈一帧靠 sim_stamp 去重, 25 只是轮询更密)
    declare_gpu_lidar = DeclareLaunchArgument(
            'gpu_lidar', default_value='true',
            description='UE 端是否使用 GPULidar (SensorType 12)')
    declare_num_channels = DeclareLaunchArgument(
            'num_channels', default_value='64',
            description='UE 端 Lidar1 NumberOfChannels')
    declare_rotation_hz = DeclareLaunchArgument(
            'rotation_frequency', default_value='10.0',
            description='UE 端 Lidar1 RotationsPerSecond')
    airsim_lidar = Node(
            package='flylab_flight',
            executable='airsim_lidar',
            name='airsim_lidar',
            output='screen',
            condition=IfCondition(LaunchConfiguration('lidar')),
            parameters=[{'use_gpu_lidar': LaunchConfiguration('gpu_lidar'),
                         'num_channels': LaunchConfiguration('num_channels'),
                         'rotation_frequency': LaunchConfiguration('rotation_frequency'),
                         'lidar_period_ms': 25}])

    # ---- 导航传感器 (GPS/气压计/磁力计) ----
    airsim_nav = Node(
            package='flylab_flight',
            executable='airsim_nav',
            name='airsim_nav',
            output='screen',
            condition=IfCondition(LaunchConfiguration('nav')),
            parameters=[{'period_ms': 20}])

    ld = LaunchDescription()

    ld.add_action(declare_scene)
    ld.add_action(declare_depth)
    ld.add_action(declare_ego_depth)
    ld.add_action(declare_yopo)
    ld.add_action(declare_uast)
    ld.add_action(declare_imu)
    ld.add_action(declare_odom)
    ld.add_action(declare_lidar)
    ld.add_action(declare_nav)
    ld.add_action(declare_gpu_lidar)
    ld.add_action(declare_num_channels)
    ld.add_action(declare_rotation_hz)
    ld.add_action(airsim_camera_scene)
    ld.add_action(airsim_camera_depth)
    ld.add_action(airsim_camera_ego_depth)
    ld.add_action(airsim_camera_yopo_rgb)
    ld.add_action(airsim_camera_yopo_depth)
    ld.add_action(airsim_camera_uast_rgb)
    ld.add_action(airsim_camera_uast_depth)
    ld.add_action(airsim_imu)
    ld.add_action(airsim_odom)
    ld.add_action(airsim_lidar)
    ld.add_action(airsim_nav)
    return ld
