import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    # sensors:=true (默认) 时随链路启动内置传感节点; 地面站常驻传感层
    # (sensors.launch.py) 已在发布同一批话题, 故经地面站启动时注入
    # sensors:=false 避免双实例重复发布
    declare_sensors = DeclareLaunchArgument(
            'sensors', default_value='true',
            description='是否启动内置传感节点 (地面站托管传感层时传 false)')

    # RViz2 显示配置: flylab_flight 适配版 fast_lio.rviz
    # (话题 /cloud_registered /cloud_registered_body /Odometry /path, TF camera_init -> body)
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')
    declare_rviz = DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否启动 RViz 监视建图结果')
    declare_rviz_cfg = DeclareLaunchArgument(
            'rviz_cfg', default_value=os.path.join(
                pkg_share, 'rviz', 'fast_lio', 'fast_lio.rviz'))
    fast_lio_rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_cfg],
            condition=IfCondition(rviz_use))

    # FAST-LIO 估计器
    # 配置目录: flylab_flight/configs/fast_lio/
    #   fast_lio.yaml: lid_topic=/airsim/lidar/points, imu_topic=/airsim/imu/data
    #   lidar_type=2 (velodyne), timestamp_unit=0 (秒), 零位外参
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    declare_config_path = DeclareLaunchArgument(
            'config_path', default_value=os.path.join(pkg_share, 'configs', 'fast_lio'),
            description='fast_lio yaml 配置文件所在目录')
    declare_config_file = DeclareLaunchArgument(
            'config_file', default_value='fast_lio.yaml',
            description='fast_lio 配置文件名')
    # UE 端雷达类型: true=GPU 雷达 (SensorType 8, 深度渲染, 异步采集), false=CPU 雷达 (SensorType 6)
    declare_gpu_lidar = DeclareLaunchArgument(
            'gpu_lidar', default_value='true',
            description='UE 端是否使用 GPULidar (需 settings.json 中 Lidar1 SensorType=8)')
    # UE 端 Lidar1 配置 (必须与 settings.json 一致, 影响 ring 重建与时间模型):
    #   num_channels = NumberOfChannels, rotation_frequency = RotationsPerSecond
    declare_num_channels = DeclareLaunchArgument(
            'num_channels', default_value='64',
            description='UE 端 Lidar1 NumberOfChannels (settings.json)')
    declare_rotation_hz = DeclareLaunchArgument(
            'rotation_frequency', default_value='10.0',
            description='UE 端 Lidar1 RotationsPerSecond (settings.json)')
    run_fast_lio = Node(
            package='fast_lio',
            executable='fastlio_mapping',
            name='fastlio_mapping',
            output='screen',
            parameters=[PathJoinSubstitution([config_path, config_file])])

    # FAST-LIO 链路数据源 (可插拔): 传感器节点 + 输入适配桥接
    #   - airsim_lidar: 原始点云 (传感器系 NED, 逐点时间模型; CPU 雷达快照模型 /
    #     GPU 雷达段级真实渲染时刻), 参数须与 UE 端 settings.json 的 Lidar1 一致
    #   - airsim_imu: FLU IMU 200Hz (与点云同一时间轴)
    #   - bridge_fastlio: 点云 NED->FLU + 雷达挂载外参静态 TF, 输出
    #     /airsim/lidar/points 供 fast_lio.yaml 消费
    # gpu_lidar:=true 需 UE 端 settings.json 中 Lidar1 SensorType=8
    airsim_lidar = Node(
            package='flylab_flight',
            executable='airsim_lidar',
            name='airsim_lidar',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'use_gpu_lidar': LaunchConfiguration('gpu_lidar'),
                         'num_channels': LaunchConfiguration('num_channels'),
                         'rotation_frequency': LaunchConfiguration('rotation_frequency'),
                         'lidar_period_ms': 50}])  # 须 < 扫描周期(100ms), 靠 sim_stamp 去重保证每圈一帧; 等周期轮询会拍频混叠
    airsim_imu = Node(
            package='flylab_flight',
            executable='airsim_imu',
            name='airsim_imu',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'period_ms': 5}])
    # 时钟基准广播源: 仿真时间 -> ROS 时间的线性映射 offset 必须全链路共享。
    # 缺了它, airsim_lidar/airsim_imu 各自 EMA 自校准, 轴间错位可达数百 ms
    # (实测 ~480ms), FAST-LIO 去畸变/前向传播用错位姿, 建图糊/漂。
    airsim_odom = Node(
            package='flylab_flight',
            executable='airsim_odom',
            name='airsim_odom',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sensors')),
            parameters=[{'odom_period_ms': 10}])
    bridge_fastlio = Node(
            package='flylab_flight',
            executable='bridge_fastlio',
            name='bridge_fastlio',
            output='screen')

    ld = LaunchDescription()

    ld.add_action(declare_rviz)
    ld.add_action(declare_rviz_cfg)
    ld.add_action(declare_config_path)
    ld.add_action(declare_config_file)
    ld.add_action(declare_gpu_lidar)
    ld.add_action(declare_num_channels)
    ld.add_action(declare_rotation_hz)
    ld.add_action(declare_sensors)
    ld.add_action(airsim_lidar)
    ld.add_action(airsim_imu)
    ld.add_action(airsim_odom)
    ld.add_action(bridge_fastlio)
    ld.add_action(run_fast_lio)
    ld.add_action(fast_lio_rviz_node)
    return ld
