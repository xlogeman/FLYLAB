#!/usr/bin/env python3
"""进程启动命令与指令字符串 (ros2 run/launch、AirSim 飞控命令、反控
模式枚举) —— 工具栏各面板经 ManagedProcess 拉起/回收的命令都在这里。"""

from .gimbal import TELEOP_YAW_RATE_DEG_S
from .paths import ARUCO_PARAMS_FILE

# ---------- ArUco 降落 (主窗口独立按钮) ----------
# 点击拉起 marker_landing_node（接管 offboard → 视觉对齐调速下降 → 切 PX4
# AUTO.LAND），再点发 landing_stop 取消。与算法下拉框互不影响。
# 参数来自 flylab_vision/configs/aruco.yaml（--params-file 携带, -p 可临时覆盖）。
# 前提: 通信链路在跑 + 已解锁升空 + 运行 enables_landing 的算法
LANDING_CMD = ['ros2', 'run', 'flylab_vision', 'marker_landing_node',
               '--ros-args', '--params-file', ARUCO_PARAMS_FILE]
LANDING_START_CMD = 'landing_start'
LANDING_STOP_CMD = 'landing_stop'

# ---------- 视觉反控降落模式 (算法注册表 landing_modes 声明) ----------
# 反控形态随算法: 声明了多个 landing_modes 的算法 (码检测) 在"接管控制→
# 视觉反控"子菜单显示模式子项, 未声明的不显示模式子项:
#   图像空间 = 现有逻辑 (cx/cy/面积图像伺服, 不依赖 3D 位姿)
#   3D 姿态  = 以码的实际距离 (solvePnP 位姿, 经云台姿态旋到机体系) 米级闭环
#              降落 —— 前提是位姿尺度可信 (码边长准确或已标定)
# 模式经 -p landing_mode:=<mode> 传给 marker_landing_node。其他算法将来可在
# ALGORITHMS 注册各自的反控形态。
LANDING_MODE_IMAGE = 'image'
LANDING_MODE_POSE3D = 'pose3d'

# ---------- 目标追踪 (画面框选即追踪) ----------
# 流程: 菜单启动追踪节点 (yolo_track/ortrack) → 画面拖出矩形松开即发 ROI
# (latched) + track_begin 自动锁定 (yolo: 框选区检测裁块出 ReID 外观向量,
# 逐帧余弦相似度续跟; ortrack: 直接裁 128 模板逐帧匹配), 追踪中重新框选
# 即换目标; 停止靠工具栏"停止算法" (无独立取消指令)。ROI 进入追踪即消费。
TRACK_BEGIN_CMD = 'track_begin'
# 目标追踪反控 (接管控制菜单 → 追踪节点, 与 ArUco 降落反控同一机制):
# 追踪节点接管 offboard 拿到飞机控制权 (悬停跟拍 + 机头跟随), 云台伺服
# 让目标保持在画面中央; 再点菜单项或停止算法即交还控制权
TRACK_TAKEOVER_START_CMD = 'track_takeover_start'
TRACK_TAKEOVER_STOP_CMD = 'track_takeover_stop'
# 目标追踪反控模式 (菜单子项; 随 track_takeover_start 以模式后缀下发
# 节点, 如 "track_takeover_start dive_curve", 同 landing_mode 的传参约定)
TRACK_TAKEOVER_GIMBAL = 'gimbal'          # 悬停跟拍 (悬停/高度环 + 机头跟随)
TRACK_TAKEOVER_DIVE_CURVE = 'dive_curve'          # 曲线打击: 两相制导定速撞击
TRACK_TAKEOVER_DIVE_STRAIGHT = 'dive_straight'    # 直线打击: 全程沿视线不分相
TRACK_TAKEOVER_BODYFOLLOW_HORIZ = 'bodyfollow_horiz'  # 机体跟随-水平: 保持水平距离跟随
TRACK_TAKEOVER_BODYFOLLOW_SLANT = 'bodyfollow_slant'  # 机体跟随-直线: 斜距半径 + 俯角观察角球面跟随

# ---------- 手动遥控 (双摇杆 → offboard 速度, 执行节点 flylab_vision/teleop_node) ----------
TELEOP_SO3_CMD = 'teleop_so3'
TELEOP_ATTITUDE_CMD = 'teleop_attitude'
TELEOP_VELOCITY_CMD = 'teleop_velocity'
TELEOP_START_CMD = 'teleop_start'
TELEOP_STOP_CMD = 'teleop_stop'
TELEOP_CMD = ['ros2', 'run', 'flylab_vision', 'teleop_node',
              '--ros-args',
              '-p', 'hover_thrust:=0.5',  # SITL 初值，按机型标定
              '-p', 'thrust_span:=0.15', '-p', 'tilt_deg:=15.0',
              '-p', 'v_xy:=10.0',          # 平移速度上限 m/s (默认5.0; 飞控按 MPC_XY_VEL_MAX 二次夹紧)
              '-p', 'v_z:=3.0',            # 升降速度上限 m/s (默认2.0; 飞控按 MPC_Z_VEL_MAX_UP/DN 二次夹紧)
              '-p', f'yaw_rate_deg:={TELEOP_YAW_RATE_DEG_S}']  # 与 gimbal.TELEOP_YAW_RATE_DEG_S 同源

# ---------- 航线飞行 (地图航点 → offboard 逐点导航, 执行节点 flylab_vision/route_node) ----------
# 航点经 /flylab/route_waypoints (latched) 随编辑即时下发 (见 topics.py),
# "开始飞行/取消" 走 CMD_TOPIC 命令字; 布防(勾选航线飞行)时拉起节点进程
ROUTE_START_CMD = 'route_start'
ROUTE_STOP_CMD = 'route_stop'
ROUTE_NODE_CMD = ['ros2', 'run', 'flylab_vision', 'route_node']

# ---------- CBF 安全滤波 (安全模式按钮拉起, 遥控速度指令防碰撞偏转) ----------
# cbf_safety.launch: airsim_lidar + cbf_pc_selector —— 遥控接管会退出飞行
# 链路 (雷达采集在链路里), 故雷达采集并入本链路, 纯遥控时点云不断流。
# CBF 滤波器本体已内嵌 teleop_node, 无需独立进程。
# 配置 sim_flylab.yaml: 雷达话题/视场角, 已对齐 UE 端 Lidar1 (VFOV -7~+52)
CBF_PC_SELECTOR_CMD = ['ros2', 'launch', 'cbf_pc_selector', 'cbf_safety.launch.py']
# 安全模式开启前等待首帧障碍点云的超时 (秒): 覆盖 launch 拉起 + DDS 发现 +
# AirSim RPC 连接 + 首帧点云; 超时未收到即判定无激光雷达, 不开启滤波。
# 5s 给 WSL2 冷启动与 RPC 波动留余量 (节点端已修去构造期 2s 空等, 正常
# ~1s 内应收到首帧, 此值只兜异常)
CBF_PC_DETECT_TIMEOUT = 5.0

# ---------- 通信链路 (地面站一键拉起) ----------
# uXRCE-DDS: PX4 ↔ ROS2 直连桥, UDP 8888, 供 tracker:=uxrce / marker_landing 链路
UXRCE_CMD = ['MicroXRCEAgent', 'udp4', '-p', '8888']
# MAVROS: 14542 专属实例 (14580 会被 AirSim 抢占, 详见 README)
MAVROS_CMD = ['ros2', 'run', 'mavros', 'mavros_node', '--ros-args',
              '-p', 'fcu_url:=udp://:14542@', '-p', 'tgt_system:=1',
              '-p', 'tgt_component:=1']
# 注: setpoint_raw 插件的 thrust_scaling 不能经命令行/params-file 下发
# (插件子节点 use_global_arguments(false) 隔离全局参数), 由 flylab_control
# 的 MAVROS 客户端启动时运行时自动设置 (见 ensureThrustScaling)

# ---------- 飞行控制 (AirSim API 经 MAVLink 控制通道直发 PX4, 与 offboard tracker 独立) ----------
VEHICLE_CMDS = [
    {'name': '解锁 (Arm)',     'cmd': 'arm'},
    {'name': '起飞 (Takeoff)', 'cmd': 'takeoff'},
    {'name': '降落 (Land)',    'cmd': 'land'},
    {'name': '悬停 (Hover)',   'cmd': 'hover'},
    {'name': '返航 (GoHome)',  'cmd': 'gohome'},
    {'name': '上锁 (Disarm)',  'cmd': 'disarm'},
]
