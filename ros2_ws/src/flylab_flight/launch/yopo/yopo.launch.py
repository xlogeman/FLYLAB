import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node

# YOPOv1 目标点避障一键启动 (上游 TJU-Aerial-Robotics/YOPO, 深度单目端到端):
#   ros2 launch flylab_flight yopo.launch.py                  # 默认 MAVROS 链路
#   ros2 launch flylab_flight yopo.launch.py tracker:=uxrce   # uXRCE-DDS 链路
# 地面站入口: 自主飞行 → 规划避障 → yopov1避障 (need_link 门控 + 传感门控,
#   mavros:=false 由 flight_panel 注入)
# 组件: 1. yopo_net (YOPOv1 推理节点, 纯 Python 非 colcon 包, 随本包安装到
#          share/flylab_flight/yopo/YOPO, 以该目录为 cwd 启动 —— config 包导入
#          与权重相对路径都依赖该目录; 运行配置真源 configs/yopo/<config>.yaml
#          经 --config 注入覆盖脚本内置上游默认话题: 订阅 /airsim/odom +
#          /airsim/cam/yopo_cam/image_raw (DepthPerspective 32FC1 米) +
#          /move_base_simple/goal, 50Hz 发 PositionCommand -> /planning/pos_cmd,
#          无需桥接。输入来自常驻传感层 sensors.launch.py —— 地面站自动拉起,
#          命令行须先手动启动, 本 launch 不再内置传感节点)
#       2. MAVROS 桥 (14542) / MicroXRCEAgent (tracker:=uxrce + xrce:=true)
#       3. tracker_mavros / tracker_uxrce (非 chase_mode: RViz 点 2D Goal Pose
#          接管, 到达后交还 QGC; 点目标即 yopo_net 的 /move_base_simple/goal,
#          与 tracker 同源触发)
#       4. RViz (rviz/yopo/yopo.rviz: 候选轨迹 /yopo_net/* 可视化 + 2D Goal
#          Pose 点目标工具; 深度图/里程计已对接 flylab 常驻话题)
# 前提: PX4 SITL + UE/AirSim 已启动; settings.json 的 yopo_cam (DepthPerspective)
#       与常驻传感层转发须就位
# 可选参数:
#   tracker:=uxrce|mavros   跟踪链路选择 (默认 mavros)
#   xrce:=true              启动 MicroXRCEAgent udp4 -p 8888
#   mavros:=false           不随 launch 启动 MAVROS (已手动启动时用)
#   fcu_url:=udp://:14542@  MAVROS 连接串 (默认 MAVROS 专属实例)
#   config:=<文件名>        YOPO 运行配置文件名 (configs/yopo/ 下, 默认 yopo.yaml)
#   rviz:=false             不启动 RViz (此时无点目标入口, 命令行需自发 goal)


def generate_launch_description():
    pkg_share = get_package_share_directory('flylab_flight')
    # YOPOv1 (纯 Python 推理节点, 非 colcon 包) 随本包整体安装 (CMakeLists install),
    # 脚本以 cwd=包内目录方式起 (config 包导入与权重相对路径都依赖该目录)
    yopo_dir = os.path.join(pkg_share, 'yopo', 'YOPO')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'yopo', 'yopo.rviz')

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
        DeclareLaunchArgument('rviz', default_value='true', description='是否启动 RViz (点目标入口)'),
        DeclareLaunchArgument('xrce', default_value='false', description='启动 MicroXRCEAgent (tracker:=uxrce 时需要)'),
        DeclareLaunchArgument('tracker', default_value='mavros', choices=['mavros', 'uxrce'],
                              description='轨迹跟踪链路: mavros=MAVROS 桥 (默认) / uxrce=uXRCE-DDS 直连'),
        DeclareLaunchArgument('mavros', default_value='true', description='是否随 launch 启动 MAVROS'),
        DeclareLaunchArgument('fcu_url', default_value='udp://:14542@', description='MAVROS 连接串'),
        DeclareLaunchArgument('config', default_value='yopo.yaml',
                              description='YOPO 运行配置文件名 (configs/yopo/ 下)'),

        # 可选: MicroXRCEAgent (PX4 与 ROS2 的 uXRCE-DDS 桥)
        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='screen',
            condition=IfCondition(start_xrce),
        ),

        # 1. YOPOv1 推理节点 (纯 Python; 运行配置真源 configs/yopo/<config>.yaml 经
        #    --config 注入, 覆盖脚本内置上游默认话题/目标点)
        ExecuteProcess(
            cmd=['python3', os.path.join(yopo_dir, 'test_yopo_ros.py'),
                 '--config', PathJoinSubstitution([pkg_share, 'configs', 'yopo', LaunchConfiguration('config')])],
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

        # 3. 轨迹跟踪节点 (按 tracker 参数二选一; 非 chase: 点目标后接管,
        #    到达后交还 QGC; pos_cmd_topic 默认 /planning/pos_cmd 正对接收端。
        #    goal_pose 重映射: tracker 的接管触发订阅 /goal_pose (EGO 链路语义),
        #    而 YOPOv1 的 RViz 点目标发 /move_base_simple/goal (yopo_net 同订),
        #    重映射后一次点击同时触发 yopo_net 规划与 tracker 接管)
        Node(
            package='flylab_flight',
            executable='tracker_mavros',
            name='tracker_mavros_node',
            output='screen',
            remappings=[('/goal_pose', '/move_base_simple/goal')],
            condition=IfCondition(PythonExpression(["'", tracker, "' == 'mavros'"])),
        ),
        Node(
            package='flylab_flight',
            executable='tracker_uxrce',
            name='tracker_uxrce_node',
            output='screen',
            remappings=[('/goal_pose', '/move_base_simple/goal')],
            condition=IfCondition(PythonExpression(["'", tracker, "' == 'uxrce'"])),
        ),

        # 4. RViz 可视化 (rviz/yopo/yopo.rviz; rviz:=false 可关闭)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_yopo_v1',
            output='screen',
            arguments=['-d', rviz_config_file],
            condition=IfCondition(use_rviz),
        ),
    ])
