import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

# SUPER 避障飞行一键启动:
#   ros2 launch flylab_flight fly_super.launch.py                     # 默认 MAVROS 链路
#   ros2 launch flylab_flight fly_super.launch.py tracker:=uxrce      # uXRCE-DDS 链路
# 组件: 1. airsim_lidar + airsim_odom + bridge_super (点云配准/去畸变)
#       2. fsm_node (SUPER 规划器, 目标点来自 /goal_pose_3d)
#       3. super_cmd_bridge (mars -> 标准 PositionCommand)
#       4. MAVROS 桥 (14542) / MicroXRCEAgent (tracker:=uxrce + xrce:=true)
#       5. tracker_mavros / tracker_uxrce (RViz 点目标接管, 到达后交还 QGC)
#       6. RViz
# 前提: PX4 SITL + UE/AirSim 已启动; settings.json 需含 Lidar1
#       (默认 GPU 雷达 SensorType 8, 与 fast_lio 链路共用 configs/fast_lio/settings.json)
# 可选参数:
#   tracker:=uxrce|mavros   跟踪链路选择 (默认 mavros)
#   xrce:=true              启动 MicroXRCEAgent udp4 -p 8888
#   mavros:=false           不随 launch 启动 MAVROS (已手动启动时用)
#   fcu_url:=udp://:14542@  MAVROS 连接串 (默认 MAVROS 专属实例)
#   rviz:=false             不启动 RViz
#   config:=<文件名>        SUPER 配置文件 (configs/super_planner/ 下的文件名,
#                           默认 flylab_flight_super.yaml; 地面站按机型注入
#                           机型专用配置 <机型>.yaml)
#   board_tty:=/dev/pts/N   状态板输出终端 (flylab 定制: 打印汇总为常驻表格).
#                           ros2 launch 给节点 stdout 的管道上无法原位刷新表格,
#                           地面站会自动传入自己的终端; 手动终端启动时可传 $(tty)


def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')

    rviz_config_file = os.path.join(pkg_share, 'rviz', 'super_planner', 'super_planner.rviz')

    use_rviz = LaunchConfiguration('rviz', default='true')
    start_xrce = LaunchConfiguration('xrce', default='false')
    tracker = LaunchConfiguration('tracker', default='mavros')
    start_mavros = LaunchConfiguration('mavros', default='true')
    fcu_url = LaunchConfiguration('fcu_url', default='udp://:14542@')
    gpu_lidar = LaunchConfiguration('gpu_lidar', default='true')
    # 内置传感节点开关: 地面站常驻传感层 (sensors.launch.py) 已在发布同一批
    # 话题, 经地面站启动时注入 sensors:=false 避免双实例重复发布
    use_sensors = LaunchConfiguration('sensors', default='true')
    # SUPER 配置文件名 (configs/super_planner/ 下), 地面站按机型传
    # <机型>.yaml, 未传时用默认 flylab_flight_super.yaml
    super_config = LaunchConfiguration('config', default='flylab_flight_super.yaml')
    # 状态板输出终端: 空 = 回退检测 stdout 是否为 TTY (经 ros2 launch 时恒否)
    board_tty = LaunchConfiguration('board_tty', default='')

    # MAVROS 启动条件: tracker 选了 mavros 且 mavros 参数未关闭
    need_mavros = PythonExpression([
        "'", tracker, "' == 'mavros' and '", start_mavros, "' == 'true'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='是否启动 RViz'),
        DeclareLaunchArgument('xrce', default_value='false', description='是否启动 MicroXRCEAgent (tracker:=uxrce 时需要)'),
        DeclareLaunchArgument('tracker', default_value='mavros', choices=['mavros', 'uxrce'],
                              description='轨迹跟踪链路: mavros=MAVROS 桥 (默认) / uxrce=uXRCE-DDS 直连'),
        DeclareLaunchArgument('mavros', default_value='true', description='是否随 launch 启动 MAVROS'),
        DeclareLaunchArgument('fcu_url', default_value='udp://:14542@', description='MAVROS 飞控连接串'),
        DeclareLaunchArgument('gpu_lidar', default_value='true',
                              description='UE 端是否使用 GPULidar (需 settings.json 中 Lidar1 SensorType=8)'),
        DeclareLaunchArgument('sensors', default_value='true',
                              description='是否启动内置传感节点 (地面站托管传感层时传 false)'),
        DeclareLaunchArgument('config', default_value='flylab_flight_super.yaml',
                              description='SUPER 配置文件名 (configs/super_planner/ 下), 可按机型选择'),
        DeclareLaunchArgument('board_tty', default_value='',
                              description='状态板输出终端 (/dev/pts/N), 地面站自动注入'),

        # 可选: MicroXRCEAgent (PX4 与 ROS2 的 uXRCE-DDS 桥)
        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='screen',
            condition=IfCondition(start_xrce),
        ),

        # 1. AirSim 直连传感器节点 (可插拔) + SUPER 输入适配桥接:
        #    airsim_lidar  原始点云 (传感器系 NED, 逐点时间模型)
        #    airsim_odom   真值里程计 100Hz (与点云同一时间轴)
        #    bridge_super  点云 NED->world ENU (位姿时间对齐 + 去畸变 + 机身过滤)
        #                  并把 /airsim/odom 转发为 SUPER 的 /lidar_slam/odom
        #    gpu_lidar:=true (默认) 走 GPULidar (SensorType 8, 与 fast_lio 链路共用同一 UE 配置)
        Node(
            package='flylab_flight',
            executable='airsim_lidar',
            name='airsim_lidar',
            output='screen',
            condition=IfCondition(use_sensors),
            # lidar_period_ms=25: 缩小帧龄抖动 (0~100ms -> 0~25ms), 降低点云
            # 安放误差; 40Hz 轻量 RPC 只读 UE 缓存帧, 重复帧由节点内去重过滤
            parameters=[{'use_gpu_lidar': LaunchConfiguration('gpu_lidar'),
                         'lidar_period_ms': 25}],
        ),
        Node(
            package='flylab_flight',
            executable='airsim_odom',
            name='airsim_odom',
            output='screen',
            condition=IfCondition(use_sensors),
            parameters=[{'odom_period_ms': 10}],
        ),
        Node(
            package='flylab_flight',
            executable='bridge_super',
            name='bridge_super',
            output='screen',
            parameters=[{'body_filter_radius': 0.5}],
        ),

        # 2. SUPER 规划器 (配置真源: flylab_flight/configs/super_planner/<config>.yaml,
        #    编译后安装到 share, 此处以绝对路径传入, 绕过 fsm_node 的源码树默认查找;
        #    config:= 可按机型选机型专用配置)
        Node(
            package='super_planner',
            executable='fsm_node',
            name='super_fsm_node',
            output='screen',
            parameters=[{'config_name': [
                pkg_share, '/configs/super_planner/', super_config]},
                {'status_board_tty': board_tty}],
        ),

        # 3. SUPER 输出桥接: /super/pos_cmd (mars) -> /planning/pos_cmd (标准, tracker 订阅)
        Node(
            package='flylab_flight',
            executable='super_cmd_bridge',
            name='super_cmd_bridge_node',
            output='screen',
        ),

        # 4. MAVROS 桥 (仅 tracker:=mavros 时启动, mavros:=false 可关闭)
        Node(
            package='mavros',
            executable='mavros_node',
            name='mavros',
            output='screen',
            parameters=[{
                'fcu_url': fcu_url,
                'gcs_url': '',
                'tgt_system': 1,
                'tgt_component': 1,
            }],
            condition=IfCondition(need_mavros),
        ),

        # 5. 轨迹跟踪节点 (按 tracker 参数二选一; 订阅 /planning/pos_cmd 默认值)
        Node(
            package='flylab_flight',
            executable='tracker_mavros',
            name='tracker_mavros_node',
            output='screen',
            condition=IfCondition(PythonExpression(["'", tracker, "' == 'mavros'"])),
        ),
        Node(
            package='flylab_flight',
            executable='tracker_uxrce',
            name='tracker_uxrce_node',
            output='screen',
            condition=IfCondition(PythonExpression(["'", tracker, "' == 'uxrce'"])),
        ),

        # 6. RViz 可视化 (rviz:=false 可关闭)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen',
            condition=IfCondition(use_rviz),
        ),
    ])
