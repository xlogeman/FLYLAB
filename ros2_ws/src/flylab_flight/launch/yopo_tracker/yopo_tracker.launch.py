import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node

# YOPO 端到端目标追踪一键启动 (追踪 BeimingSim WalkerNPC 行人等目标):
#   ros2 launch flylab_flight yopo_tracker.launch.py                  # 默认 MAVROS 链路
#   ros2 launch flylab_flight yopo_tracker.launch.py tracker:=uxrce   # uXRCE-DDS 链路
# 地面站入口: 自主飞行 → 追踪避障 → yopo-track (need_link 门控 + 传感门控,
#   mavros:=false rviz:=false 由 flight_panel 注入)
# 组件: 1. yopo_net (YOPO-Tracker 推理节点, 纯 Python 非 colcon 包, 随本包安装到
#          share/flylab_flight/yopo/; 输入来自常驻传感层 sensors.launch.py
#          —— 地面站自动拉起, 命令行须先手动启动, 本 launch 不再内置传感节点。
#          订阅 /airsim/odom + /airsim/cam/{front_cam,yopo_cam}/image_raw,
#          50Hz 发 quadrotor_msgs/PositionCommand -> /planning/pos_cmd, 无需桥接)
#       2. MAVROS 桥 (14542) / MicroXRCEAgent (tracker:=uxrce + xrce:=true)
#       3. tracker_mavros / tracker_uxrce (chase_mode 追踪接管: 解锁后自动切
#          OFFBOARD, YOPO 锁定目标前悬停等待, 锁定后跟随 50Hz 指令流;
#          无 RViz 点目标语义, 到达检测禁用 —— 追移动目标永不"到达")
#       4. RViz (rviz/yopo_tracker/yopo_tracker.rviz: 候选轨迹/目标预测可视化)
# 前提: PX4 SITL + UE/AirSim 已启动; settings.json 的 front_cam(彩色)+yopo_cam
#       (DepthPerspective) 须与 configs/yopo_tracker/yopo_tracker.yaml 头注约束一致
# 可选参数:
#   tracker:=uxrce|mavros   跟踪链路选择 (默认 mavros)
#   xrce:=true              启动 MicroXRCEAgent udp4 -p 8888
#   mavros:=false           不随 launch 启动 MAVROS (已手动启动时用)
#   fcu_url:=udp://:14542@  MAVROS 连接串 (默认 MAVROS 专属实例)
#   config:=<文件名>        YOPO 运行配置文件名 (configs/yopo_tracker/ 下, 默认 yopo_tracker.yaml)
#   rviz:=false             不启动 RViz


def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')
    # YOPO-Tracker 随本包整体安装 (CMakeLists install), 脚本以 cwd=包目录方式起
    # (config 包导入与权重相对路径都依赖该目录)
    yopo_dir = os.path.join(pkg_share, 'yopo', 'YOPO-Tracker')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'yopo_tracker', 'yopo_tracker.rviz')

    use_rviz = LaunchConfiguration('rviz', default='true')
    start_xrce = LaunchConfiguration('xrce', default='false')
    tracker = LaunchConfiguration('tracker', default='mavros')
    start_mavros = LaunchConfiguration('mavros', default='true')
    fcu_url = LaunchConfiguration('fcu_url', default='udp://:14542@')

    # MAVROS 启动条件: tracker 选了 mavros 且 mavros 参数未关闭
    need_mavros = PythonExpression([
        "'", tracker, "' == 'mavros' and '", start_mavros, "' == 'true'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='是否启动 RViz'),
        DeclareLaunchArgument('xrce', default_value='false', description='启动 MicroXRCEAgent (tracker:=uxrce 时需要)'),
        DeclareLaunchArgument('tracker', default_value='mavros', choices=['mavros', 'uxrce'],
                              description='轨迹跟踪链路: mavros=MAVROS 桥 (默认) / uxrce=uXRCE-DDS 直连'),
        DeclareLaunchArgument('mavros', default_value='true', description='是否随 launch 启动 MAVROS'),
        DeclareLaunchArgument('fcu_url', default_value='udp://:14542@', description='MAVROS 连接串'),
        DeclareLaunchArgument('config', default_value='yopo_tracker.yaml',
                              description='YOPO 运行配置文件名 (configs/yopo_tracker/ 下)'),

        # 可选: MicroXRCEAgent (PX4 与 ROS2 的 uXRCE-DDS 桥)
        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='screen',
            condition=IfCondition(start_xrce),
        ),

        # 1. YOPO 推理节点 (纯 Python; 运行配置真源 configs/yopo_tracker/<config>.yaml 经
        #    --config 注入, 覆盖脚本内置上游默认话题/阈值)
        ExecuteProcess(
            cmd=['python3', os.path.join(yopo_dir, 'test_yopo_ros.py'),
                 '--config', PathJoinSubstitution([pkg_share, 'configs', 'yopo_tracker', LaunchConfiguration('config')])],
            cwd=yopo_dir,
            output='screen',
        ),

        # 2. MAVROS 桥 (仅 tracker:=mavros 时启动, mavros:=false 可关闭)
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

        # 3. 轨迹跟踪节点 (按 tracker 参数二选一; chase_mode: 启动即进入规划
        #    模式自动接管, 适配 YOPO 自主追目标语义, 见 trajectory_tracker.hpp)
        Node(
            package='flylab_flight',
            executable='tracker_mavros',
            name='tracker_mavros_node',
            output='screen',
            parameters=[{'chase_mode': True}],
            condition=IfCondition(PythonExpression(["'", tracker, "' == 'mavros'"])),
        ),
        Node(
            package='flylab_flight',
            executable='tracker_uxrce',
            name='tracker_uxrce_node',
            output='screen',
            parameters=[{'chase_mode': True}],
            condition=IfCondition(PythonExpression(["'", tracker, "' == 'uxrce'"])),
        ),

        # 4. RViz 可视化 (rviz:=false 可关闭)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_yopo',
            output='screen',
            arguments=['-d', rviz_config_file],
            condition=IfCondition(use_rviz),
        ),
    ])
