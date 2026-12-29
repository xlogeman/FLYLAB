# FLYLAB 避障算法接入报告

本文回答三个问题：规划器给出了什么，谁把它变成飞机的姿态与推力，飞机运动后谁接收反馈。分析基于 FLYLAB 当前工作区、本地 PX4 v1.15.2 及下文注明的对照工程。默认采用单机、AirSim 真值里程计和 ROS 2 启动配置。

**当前架构。** EGO、SUPER、YOPO 和 YOPO-Tracker 在轨迹采样后都能给出期望位置、速度、加速度和偏航参考。FLYLAB 将这些参考交给 PX4 跟踪。PX4 计算期望姿态和总推力，继续完成姿态、角速度控制和电机分配。

**为什么同一规划器换了仿真环境，飞机的表现可能改变？** 原开源工程中有的示例让飞机理想跟随轨迹，有的根据加速度直接求姿态。FLYLAB 增加了 PX4 的位置与速度反馈、推力限制和 AirSim 动力学。即使发布的轨迹完全相同，实际航迹也可能不同。

| 想了解的问题 | 阅读位置 |
|---|---|
| 从地面站启动到飞完一趟，数据和控制权怎么走？ | 第 1 节，系统闭环、接管和飞控接口 |
| 四个规划器的输出是否相同？ | 第 2 节，轨迹采样、状态与时序 |
| 原工程如何飞，移植后换掉了哪些环节？ | 第 3～6 节，逐套对照图与数据流 |
| 为什么使用 SO(3)，它和 PX4 能否一起用？ | 第 7～8 节，仿真模型、外环与内环 |
| 如何判断接入正确、比较控制器性能？ | 第 9 节，验证步骤与判据 |

## 1. 仿真系统如何接入算法

仿真系统在算法两端完成适配。输入端将 AirSim 的传感器数据和任务目标送给规划器，输出端把不同形式的轨迹转换成当前时刻的运动参考值。四条链路共用轨迹跟踪器，最终由 PX4 执行控制。

```mermaid
%%{init: {"flowchart":{"nodeSpacing":36,"rankSpacing":44,"padding":8,"curve":"basis"}}}%%
flowchart TD
    A["AirSim · ROS 2 传感器与里程计"]
    A --> E["深度图 → EGO<br/>traj_server"]
    A --> S["雷达 → SUPER<br/>消息桥接"]
    A --> Y["深度图 → YOPO<br/>轨迹采样"]
    A --> T["彩色与深度图<br/>YOPO-Tracker"]
    E & S & Y & T --> P["quadrotor_msgs/PositionCommand → TrajectoryTracker"]
    P --> M["MAVROS<br/>/mavros/setpoint_raw/local"]
    P --> U["uXRCE-DDS<br/>/fmu/in/trajectory_setpoint"]
    M & U --> X["PX4 SITL · 飞行控制与电机输出"]
    X --> A
```

图中四条规划分支按任务选择，MAVROS 与 uXRCE-DDS 也二选一。图中的 PositionCommand 表示共同的消息类型，各节点仍可使用不同话题。 单机默认情况下，EGO 的轨迹点话题为 `/drone_0_planning/pos_cmd`，其余三条在公共跟踪器入口使用 `/planning/pos_cmd`。

**一次定点绕障任务如何完成**

1. **建立仿真。** Windows 端 BeimingSim 在 UE 场景中运行 Cosys-AirSim，提供机体动力学、碰撞环境和模拟传感器。WSL 端启动匹配机型的 PX4 SITL。可通过 FLYLAB 地面站管理进程，也可用 ROS 2 启动文件。地面站负责操作和监看，持续的轨迹转发由跟踪节点完成。
2. **准备观测。** [传感器启动入口](../ros2_ws/src/flylab_flight/launch/sensors.launch.py) 独立常驻运行（`ros2 launch flylab_flight sensors.launch.py`），组织 [AirSim 直连节点](../ros2_ws/src/flylab_flight/src/sensors/)。节点经 RPC 取图像、点云和运动状态并统一时间基准。示例中规划器从 `/airsim/odom` 等输入获知飞机状态。实际订阅和桥接随算法变化，见 1.1。
3. **选择一套规划器和一条通信路径。** 例如 `ros2 launch flylab_flight fly_ego.launch.py tracker:=mavros`。默认 MAVROS 通过专用端口 14542 与 PX4 通信，选择 `tracker:=uxrce` 则经 Micro XRCE-DDS Agent 传输。若地面站已经启动通信进程，应核对启动参数，避免重复实例。该命令只展示规划链路入口，不能代替场景、飞控与传感器准备。
4. **起飞并给目标。** 飞机解锁、起飞后，在 RViz 指定绕障终点。规划器依据障碍物与当前状态计算轨迹，发布连续参考点。跟踪器请求 OFFBOARD，并根据实际模式反馈决定何时下发规划点。解锁和起飞由操作者或独立流程完成。
5. **执行并重规划。** PX4 接收参考，结合自己的状态估计闭环控制。AirSim 根据电机控制量推进机体运动，更新观测。规划器据此重新评估路径，PX4 也持续修正跟踪误差。固定目标满足到达条件后，跟踪器默认请求切回定点悬停。移动目标跟随使用另一套结束逻辑。

这里有两条容易混淆的反馈路径。**规划反馈**把环境变化和里程计送回规划器，决定下一段路怎么走。**飞控反馈**把 PX4 的状态估计用于跟踪当前参考。即使两者来自同一架仿真飞机，也要检查局部原点、坐标轴、时间戳与估计延迟。

### 1.1 各算法在仿真系统中的适配

| 算法与启动入口 | 传感器和任务接入 | 输出和控制适配 |
|---|---|---|
| [EGO-Planner](../ros2_ws/src/flylab_flight/launch/ego_planner/fly_ego.launch.py) | 接入 ego_cam 深度图与 AirSim 里程计。将规划器目标重映射到 /goal_pose_3d | 保留独立的 traj_server，按无人机编号配置 B 样条和轨迹点话题，跟踪器订阅对应编号 |
| [SUPER](../ros2_ws/src/flylab_flight/launch/super_planner/fly_super.launch.py) | bridge_super 对齐点云和里程计，完成去畸变、机身点过滤及坐标配准 | super_cmd_bridge 将 MARS 消息转换为项目通用消息，接入同一跟踪器 |
| [YOPO v1](../ros2_ws/src/flylab_flight/launch/yopo/yopo.launch.py) | 以 Python 进程启动推理脚本，指定工作目录和 YAML 配置，接入 yopo_cam 米制深度图、里程计和 RViz 目标 | 脚本内生成并采样轨迹，直接发布通用消息。点选目标触发接管 |
| [YOPO-Tracker](../ros2_ws/src/flylab_flight/launch/yopo_tracker/yopo_tracker.launch.py) | 接入 front_cam 彩色图与 yopo_cam 深度图，按时间配对并结合里程计追踪目标 | 直接发布通用消息。启用 `chase_mode`，满足条件后自动请求接管，首条指令前发送悬停参考，不检查固定终点 |

### 1.2 目标和控制权如何传递

- **固定目标**　EGO 和 SUPER 使用跟踪器从 `/goal_pose` 转发的 `/goal_pose_3d`，目标高度默认设为 2 m。定点 YOPO 的启动文件把跟踪器的 `/goal_pose` 重映射到 `/move_base_simple/goal`。同一次点击分别触发规划和接管，推理脚本独立将目标高度设为 2 m。
- **移动目标**　YOPO-Tracker 从连续图像中推断目标运动，持续更新跟随轨迹。此时没有固定的任务终点。
- **接管状态**　[TrajectoryTracker](../ros2_ws/src/flylab_control/src/trajectory/trajectory_tracker.cpp#L48) 先检查飞控状态与数据时效。新定点目标会清除“已有规划点”标记，等待新指令。已解锁且允许接管时，跟踪器在切入 OFFBOARD 前补发悬停参考。进入后若仍无首帧，继续悬停。自动降落分支不请求抢回模式。
- **结束状态**　[到达检测](../ros2_ws/src/flylab_control/src/trajectory/trajectory_tracker.cpp#L148) 需要有效位置和速度。默认三维距离小于 0.5 m 且速度模长小于 0.5 m/s 才算到达。启用 `return_to_loiter` 时请求 AUTO.LOITER，否则留在 OFFBOARD 悬停。模式请求发出后还要看飞控回报，才能确认切换成功。追踪模式没有固定终点，忽略 RViz 点目标。

### 1.3 跟踪器通过哪些接口控制 PX4

四套算法共用下表。流程图标出持续发送轨迹点的话题，切换飞行模式和接收反馈使用另外的接口。方向以 FLYLAB 跟踪器为参照。

| 链路 | 操作 | ROS 2 接口 | 消息或服务类型 | 用途 |
|---|---|---|---|---|
| MAVROS | 发布 | `/mavros/setpoint_raw/local` | `mavros_msgs/msg/PositionTarget` | 持续发送局部位置、速度、加速度、偏航角和偏航角速度。规划跟踪时 type_mask 为 0 |
| MAVROS | 调用服务 | `/mavros/set_mode` | `mavros_msgs/srv/SetMode` | 请求进入 OFFBOARD 或切回 AUTO.LOITER |
| uXRCE-DDS | 发布 | `/fmu/in/trajectory_setpoint` | `px4_msgs/msg/TrajectorySetpoint` | 持续发送转换到 PX4 坐标约定的轨迹参考值 |
| uXRCE-DDS | 发布 | `/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | 周期性声明外部控制层级，维持 OFFBOARD 心跳 |
| uXRCE-DDS | 发布 | `/fmu/in/vehicle_command` | `px4_msgs/msg/VehicleCommand` | 通过 VEHICLE_CMD_DO_SET_MODE 请求切换飞行模式 |

**跟踪器订阅的反馈话题**

| 链路 | 状态与回执 | 运动反馈 |
|---|---|---|
| MAVROS | `/mavros/state` 提供连接、解锁和飞行模式状态 | `/mavros/local_position/pose` 提供位姿，`/mavros/local_position/velocity_local` 提供速度 |
| uXRCE-DDS | `/fmu/out/vehicle_status` 提供飞行状态，`/fmu/out/vehicle_command_ack` 返回模式命令的执行结果 | `/fmu/out/vehicle_local_position` 提供局部位置和速度，`/fmu/out/vehicle_attitude` 提供姿态 |

以 SUPER 为例，跟踪器从 `/planning/pos_cmd` 读取规划参考。选择 `tracker:=mavros` 时，可在 `/mavros/setpoint_raw/local` 查看下发值。选择 `tracker:=uxrce` 时，可在 `/fmu/in/trajectory_setpoint` 查看下发值。核对是否已进入 OFFBOARD 时，应查看对应的飞行状态话题。

### 1.4 从避障轨迹到电机输出的完整控制过程

四套算法在正常轨迹跟踪时都采用**位置闭环控制，叠加速度和加速度前馈**。规划器给出期望运动状态，PX4 根据实际飞行状态修正偏差，计算所需姿态和总推力。规划器**不直接下发油门**或**各电机指令**。

```mermaid
%%{init: {"flowchart":{"nodeSpacing":36,"rankSpacing":44,"padding":8,"curve":"basis"}}}%%
flowchart TD
    A["规划器 → PositionCommand → TrajectoryTracker"]
    A --> M["MAVROS<br/>/mavros/setpoint_raw/local"]
    A --> U["uXRCE-DDS<br/>/fmu/in/trajectory_setpoint"]
    M & U --> R["PX4 · 位置、速度、加速度及偏航参考"]
    R --> P["位置 P 环 + 速度前馈<br/>速度限幅"]
    P --> D["速度 PID 环 + 加速度前馈<br/>推力向量计算与限幅"]
    D --> H["推力方向 + 偏航参考<br/>姿态环 → 角速度环"]
    D -->|总推力| K["控制分配 → 电机 → AirSim"]
    H -->|力矩| K
    K -.-> S["PX4 状态估计"]
    S -.->|位置| P
    S -.->|速度| D
    S -.->|姿态与角速度| H
    K -.->|环境观测与里程计| A
    style D fill:#fff1ce,stroke:#b87919,color:#392600
    style K fill:#dcf4ed,stroke:#21816b,color:#103a31
```

图中实线表示参考指令和控制输出，虚线表示状态与环境反馈。两条通信路径按启动参数二选一。以绕障转弯为例，速度前馈告诉飞机沿曲线向哪里飞，加速度前馈给出转弯所需的运动变化。若实际航迹偏离参考曲线，位置环和速度环会继续修正。

| 控制环节 | 本项目中的源码依据 |
|---|---|
| 下发轨迹参考 | [MAVROS 客户端](../ros2_ws/src/flylab_control/src/offboard/px4_offboard_client_mavros.cpp#L220)设置 `type_mask = 0`，按加速度语义填写 `acceleration_or_force`。[uXRCE-DDS 客户端](../ros2_ws/src/flylab_control/src/offboard/px4_offboard_client_uxrce.cpp#L205)声明控制层级并写入位置、速度、加速度及偏航参考 |
| 位置与速度闭环 | [PositionControl.cpp 第 127–150 行](../px4.1.15.2/src/modules/mc_pos_control/PositionControl/PositionControl.cpp#L127)将位置误差产生的修正量与速度前馈相加，再将速度控制器输出与加速度前馈相加 |
| 推力与姿态生成 | PX4 根据加速度设定值[计算总推力和推力向量](../px4.1.15.2/src/modules/mc_pos_control/PositionControl/PositionControl.cpp#L220)，再结合偏航参考[生成姿态设定值](../px4.1.15.2/src/modules/mc_pos_control/PositionControl/PositionControl.cpp#L268) |

## 2. 四套算法的输入、输出与控制方式

| 算法 | 输入 | 输出 | 如何形成飞机的参考指令 |
|---|---|---|---|
| [3. EGO-Planner](#3-ego-planner) | 深度图、位姿、三维目标点 | B 样条控制点、节点向量、起始时间等 | traj_server 求值和求导，发布 /drone_0_planning/pos_cmd |
| [4. SUPER](#4-super) | 配准点云、里程计、三维目标点 | 主轨迹、备份轨迹及偏航规划结果 | 对选定的执行轨迹采样，发布 /super/pos_cmd，经桥接转为 /planning/pos_cmd |
| [5. YOPO v1](#5-yopo-v1) | 深度图、运动状态、目标方向 | 网络预测候选终端状态和评分 | 选取候选、生成五次多项式，在脚本内采样并发布 /planning/pos_cmd |
| [6. YOPO-Tracker](#6-yopo-tracker) | 彩色图、深度图、运动状态 | 网络预测终端状态、目标、代价、评分和轨迹时长 | 筛选候选，生成跟随轨迹并计算偏航，发布 /planning/pos_cmd |

四条链路最终都通过 [quadrotor_msgs/PositionCommand](../ros2_ws/src/ego_planner_swarm/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg) 向跟踪器提供**一个时刻的参考状态**。跟踪器读取三维位置、速度、加速度以及偏航角、偏航角速度，共 11 个标量。轨迹编号、状态和增益字段没有随这 11 个量一起发给 PX4。

可将规划器求出的整段轨迹写成 $p(t)$。速度 $v(t)=\dot p(t)$ 和加速度 $a(t)=\ddot p(t)$ 分别是一阶、二阶导数。轨迹采样器在执行时刻取出这些值，再配上偏航角与偏航角速度。EGO 的采样器是独立节点，两套 YOPO 在推理脚本内完成采样。网络推理一次、发布一个轨迹点、飞控执行一次控制计算，三者没有一一对应关系。

[跟踪器回调](../ros2_ws/src/flylab_control/src/trajectory/trajectory_tracker.cpp#L100)收到消息就缓存这 11 个量，没有根据 `trajectory_flag` 切换控制分支。接管生效且处于 OFFBOARD 时，回调立即下发新点，[定时器](../ros2_ws/src/flylab_control/src/trajectory/trajectory_tracker.cpp#L68)还会重发缓存点。因此，下游持续收到设定值不能证明上游仍在更新轨迹。

| 输入事件 | FLYLAB 的处理 |
|---|---|
| 首条规划消息尚未到达 | 接管期间发送悬停参考 |
| SUPER 发布 EMPTY | 消息桥丢弃该帧，跟踪器已有缓存不会因此清空 |
| 定点 YOPO 或 YOPO-Tracker 发布 EMPTY | 直接进入跟踪器，按消息携带的运动参考执行 |
| 规划器停止发布，飞控链路仍正常 | 跟踪器未单独检查轨迹点年龄，接管期间可能继续重发最后一个点 |

两套 YOPO 脚本均使用 20 ms 控制定时器。50 Hz 是标称采样频率，网络推理由图像回调触发。没有可用轨迹或普通轨迹超时后，定时器可直接返回。实际采样、发布和飞控接收频率需分别测量。

## 3. EGO-Planner

算法出处见 [ZJU-FAST-Lab/ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm)，本项目的实现入口为 [planner_manager.cpp](../ros2_ws/src/ego_planner_swarm/planner/plan_manage/src/planner_manager.cpp)。

```mermaid
%%{init: {"flowchart":{"nodeSpacing":105,"rankSpacing":30,"padding":8,"curve":"basis"}}}%%
flowchart TD
    L0["FLYLAB · AirSim + PX4"]
    L0 --> L1["ego_cam 深度图、里程计与目标"]
    L1 --> L2["EGO 建图与 B 样条优化"]
    L2 --> L3["traj_server → PositionCommand<br/>/drone_0_planning/pos_cmd"]
    L3 --> L4["TrajectoryTracker · 点目标接管<br/>MAVROS 或 uXRCE-DDS"]
    L4 --> L5["PX4 位置环 → 姿态与推力<br/>电机 → AirSim"]
    R0["EGO 开源仿真"]
    R0 --> R1["模拟地图、局部感知与目标"]
    R1 --> R2["EGO 建图与 B 样条优化"]
    R2 --> R3["traj_server → PositionCommand<br/>drone_0_planning/pos_cmd"]
    R3 --> R4["poscmd_2_odom"]
    R4 --> R5["按参考状态生成里程计<br/>跳过电机动力学"]
    classDef lab fill:#edf5ff,stroke:#5085bc,color:#153453
    classDef demo fill:#fff6e5,stroke:#c39650,color:#50340e
    class L0,L1,L2,L3,L4,L5 lab
    class R0,R1,R2,R3,R4,R5 demo
```

其中， SO(3) 控制器与动力学模拟器被注释，实际启用 poscmd_2_odom。本地 [ROS 2 单机示例](../ros2_ws/src/ego_planner_swarm/planner/plan_manage/launch/single_run_in_sim.launch.py)默认也走此路径。[模拟器启动文件](../ros2_ws/src/ego_planner_swarm/planner/plan_manage/launch/simulator.launch.py)单独启动时默认使用 `use_dynamic:=true`，此时走 SO3ControlComponent → SO3Command → 四旋翼动力学模拟器。

| 算法流程   | 事项                                                         |
| ---------- | ------------------------------------------------------------ |
| 深度图建图 | [启动配置](../ros2_ws/src/flylab_flight/launch/ego_planner/ego_planner.launch.py)将 /airsim/cam/ego_cam/image_raw 和里程计送入规划器。规划器更新局部占据地图，并按配置膨胀障碍物。 |
| 局部绕障   | [规划管理器](../ros2_ws/src/ego_planner_swarm/planner/plan_manage/src/planner_manager.cpp)根据当前位置和目标生成局部轨迹。碰撞段可借助 A* 搜索绕障引导路径，再优化 B 样条控制点。 |
| B 样条优化 | 规划器将 B 样条发布到 /drone_0_planning/bspline。[轨迹服务器](../ros2_ws/src/ego_planner_swarm/planner/plan_manage/src/traj_server.cpp)根据执行时间计算位置、速度、加速度和偏航参考，再发布轨迹点。 |
| 轨迹采样   | 飞行期间，[重规划状态机](../ros2_ws/src/ego_planner_swarm/planner/plan_manage/src/ego_replan_fsm.cpp)检查前方轨迹是否进入膨胀障碍区，必要时重新规划。轨迹服务器随后按新轨迹继续采样。 |

## 4. SUPER

算法出处见 [hku-mars/SUPER](https://github.com/hku-mars/SUPER)，本项目的实现入口为 [super_planner.cpp](../ros2_ws/src/SUPER/super_planner/src/super_core/super_planner.cpp)。

```mermaid
%%{init: {"flowchart":{"nodeSpacing":105,"rankSpacing":30,"padding":8,"curve":"basis"}}}%%
flowchart TD
    L0["FLYLAB · AirSim + PX4"]
    L0 --> L1["雷达与里程计 → bridge_super"]
    L1 --> L2["规划主轨迹与备份轨迹"]
    L2 --> L3["/super/pos_cmd → super_cmd_bridge<br/>/planning/pos_cmd"]
    L3 --> L4["TrajectoryTracker · 点目标接管<br/>MAVROS 或 uXRCE-DDS"]
    L4 --> L5["PX4 位置环 → 姿态与推力<br/>电机 → AirSim"]
    R0["开源 click_demo"]
    R0 --> R1["模拟点云、里程计与目标"]
    R1 --> R2["规划主轨迹与备份轨迹"]
    R2 --> R3["MARS PositionCommand<br/>/planning/pos_cmd"]
    R3 --> R4["perfect_drone_node<br/>读取位置、速度、加速度和偏航"]
    R4 --> R5["updateFlatness 更新理想状态<br/>反馈里程计和点云"]
    classDef lab fill:#edf5ff,stroke:#5085bc,color:#153453
    classDef demo fill:#fff6e5,stroke:#c39650,color:#50340e
    class L0,L1,L2,L3,L4,L5 lab
    class R0,R1,R2,R3,R4,R5 demo
```

右图选用[作者开源的 click_demo](https://github.com/hku-mars/SUPER/blob/master/mission_planner/launch/click_demo.launch.py)。本地[示例配置](../ros2_ws/src/SUPER/super_planner/config/click_smooth_ros2.yaml)与[仿真回调](../ros2_ws/src/SUPER/mars_uav_sim/perfect_drone_sim/include/perfect_drone_sim/ros2_perfect_drone_model.hpp#L163)显示，理想模型直接读取 MARS 消息。两侧虽然都出现 /planning/pos_cmd，左侧是桥接后的 quadrotor_msgs，右侧是 mars_quadrotor_msgs。

| 算法流程             | 事项                                                         |
| -------------------- | ------------------------------------------------------------ |
| 雷达点云预处理       | [bridge_super](../ros2_ws/src/flylab_flight/src/bridges/bridge_super.cpp)接收 /airsim/lidar/points_raw 和 /airsim/odom，利用位姿处理扫描期间的运动影响，并转发 SUPER 所需的里程计和点云。 |
| 局部建图             | [SUPER 主规划器](../ros2_ws/src/SUPER/super_planner/src/super_core/super_planner.cpp)利用 ROG-Map 更新环境信息，搜索路径，构建安全飞行走廊，在走廊内优化分段多项式轨迹。[默认配置](../ros2_ws/src/flylab_flight/configs/super_planner/flylab_flight_super.yaml)开启了备份轨迹规划，为需要制动的情况准备可用轨迹。是否实际生成和执行备份轨迹取决于本次规划结果。 |
| 主轨迹和备份轨迹规划 | [ROS 2 接口](../ros2_ws/src/SUPER/super_planner/include/ros_interface/ros2/fsm_ros2.hpp)对执行轨迹采样，生成 MARS 版 PositionCommand。它还提供完整多项式轨迹接口，供预测控制器读取未来多个参考状态。 |
| 消息转换             | [消息桥](../ros2_ws/src/flylab_flight/src/control/super_cmd_bridge.cpp)保留位置、速度、加速度、偏航角、偏航角速度及轨迹标识等字段。当前链路没有将完整多项式交给 MPC。 |

[采样代码](../ros2_ws/src/SUPER/super_planner/include/ros_interface/ros2/fsm_ros2.hpp#L164)将主轨迹标为 1、备份轨迹标为 2。消息桥过滤 EMPTY 后透传其余标志值。项目的 [PositionCommand 定义](../ros2_ws/src/ego_planner_swarm/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg#L12)没有为 2 定义具名常量。主备轨迹由 SUPER 选择，跟踪器统一执行选定的参考点。

### 为什么没有转发 SUPER 的姿态和推力

SUPER 根据轨迹导数和偏航参考推导姿态、机体角速度与推力相关量。而仿真系统选择 PX4 内置位置控制，[PX4 控制代码](../px4.1.15.2/src/modules/mc_pos_control/PositionControl/PositionControl.cpp)会结合实际状态重新计算推力和姿态。桥接时未转发姿态、推力、机体角速度和加加速度，因此没有直接利用这些高阶前馈量。

[SUPER 的计算代码](../ros2_ws/src/SUPER/super_planner/src/utils/geometry_utils.cpp#L300)将推力相关量计算为重力与期望加速度向量之和的模，悬停时按源码常量为 9.80 m/s²。桥接注释称其为归一化推力，与计算式不符，不能直接当作 PX4 归一化油门使用。

[原作者提供的理想仿真模型](../ros2_ws/src/SUPER/mars_uav_sim/perfect_drone_sim/include/perfect_drone_sim/ros2_perfect_drone_model.hpp)读取位置、速度、加速度和偏航角。[作者关于实机部署的说明](https://github.com/hku-mars/SUPER/issues/5)还介绍了轨迹点接高层控制器、完整多项式接 MPC 两条路径。

## 5. YOPO v1

算法出处见 [TJU-Aerial-Robotics/YOPO](https://github.com/TJU-Aerial-Robotics/YOPO)，本项目的实现入口为 [test_yopo_ros.py](../ros2_ws/src/YOPO/test_yopo_ros.py)。

```mermaid
%%{init: {"flowchart":{"nodeSpacing":105,"rankSpacing":30,"padding":8,"curve":"basis"}}}%%
flowchart TD
    L0["FLYLAB · AirSim + PX4"]
    L0 --> L1["深度图、里程计与目标"]
    L1 --> L2["终端状态预测与评分<br/>五次多项式采样"]
    L2 --> L3["PositionCommand<br/>/planning/pos_cmd"]
    L3 --> L4["TrajectoryTracker · 点目标接管<br/>MAVROS 或 uXRCE-DDS"]
    L4 --> L5["PX4 位置环 → 姿态与推力<br/>电机 → AirSim"]
    R0["YOPO-ROS2 移植版"]
    R0 --> R1["/depth_image、/sim/odom 与目标"]
    R1 --> R2["终端状态预测与评分<br/>五次多项式采样"]
    R2 --> R3["PositionCommand<br/>/so3_control/pos_cmd"]
    R3 --> R4["network_control_node 按状态切换<br/>/so3_cmd · 力与姿态"]
    R4 --> R5["quadrotor_simulator_so3<br/>旋翼转速 → 动力学 → 里程计"]
    classDef lab fill:#edf5ff,stroke:#5085bc,color:#153453
    classDef demo fill:#fff6e5,stroke:#c39650,color:#50340e
    class L0,L1,L2,L3,L4,L5 lab
    class R0,R1,R2,R3,R4,R5 demo
```

`YOPO/test_yopo_ros.py` 发布轨迹点，`Controller/src/so3_quadrotor_simulator/launch/simulator_attitude_control.launch.py` 连接控制器与动力学模拟器。模拟器根据力与姿态指令计算四个旋翼的转速。两套 YOPO 的控制分支对比见第 7 节。

| 算法流程         | 事项                                                         |
| ---------------- | ------------------------------------------------------------ |
| 深度图与目标方向 | [运行配置](../ros2_ws/src/flylab_flight/configs/yopo/yopo.yaml)指定相机、里程计和输出话题。[推理脚本](../ros2_ws/src/YOPO/test_yopo_ros.py)处理深度图，并将运动状态和目标方向整理为网络输入。 |
| 候选终端状态评分 | 网络输出 endstate_pred 和 score_pred。前者解码为候选轨迹终点的位置、速度和加速度，后者用于选择代价最低的候选。 |
| 五次多项式       | 脚本将候选终端状态旋转到世界系，再把相对位移加到起点位置。默认 `plan_from_reference: false`，起点位置和速度取自里程计，起始加速度沿用参考加速度。[三个轴分别求解五次多项式](../ros2_ws/src/YOPO/test_yopo_ros.py#L200)。 |
| 轨迹采样         | [控制回调](../ros2_ws/src/YOPO/test_yopo_ros.py#L227)在有效轨迹上按 20 ms 步长采样，并结合速度和目标方向计算偏航参考。 |

## 6. YOPO-Tracker

算法出处见 [TJU-Aerial-Robotics/YOPO-Tracker](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker)，本项目的实现入口为 [test_yopo_ros.py](../ros2_ws/src/YOPO-Tracker/test_yopo_ros.py)。

```mermaid
%%{init: {"flowchart":{"nodeSpacing":105,"rankSpacing":30,"padding":8,"curve":"basis"}}}%%
flowchart TD
    L0["FLYLAB · AirSim + PX4"]
    L0 --> L1["彩色图、深度图与里程计"]
    L1 --> L2["目标预测与候选筛选<br/>五次多项式采样"]
    L2 --> L3["PositionCommand<br/>/planning/pos_cmd"]
    L3 --> L4["TrajectoryTracker · 持续跟随<br/>MAVROS 或 uXRCE-DDS"]
    L4 --> L5["PX4 位置环 → 姿态与推力<br/>电机 → AirSim"]
    R0["开源追踪仿真"]
    R0 --> R1["/drone_0/rgb 与 /drone_0/depth<br/>/drone_0/odom"]
    R1 --> R2["目标预测与候选筛选<br/>五次多项式采样"]
    R2 --> R3["PositionCommand<br/>/so3_control/pos_cmd"]
    R3 --> R4["network_control_node 按状态切换<br/>/so3_cmd · 力与姿态"]
    R4 --> R5["quadrotor_simulator_so3<br/>旋翼转速 → 动力学 → 里程计"]
    classDef lab fill:#edf5ff,stroke:#5085bc,color:#153453
    classDef demo fill:#fff6e5,stroke:#c39650,color:#50340e
    class L0,L1,L2,L3,L4,L5 lab
    class R0,R1,R2,R3,R4,R5 demo
```

右图依据本机 `/root/YOPO-Tracker`（TJU-Aerial-Robotics/YOPO-Tracker）。[推理脚本](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker/blob/d313f8610195dc986caceff7a3616f63d7e6f31f/YOPO/test_yopo_ros.py)发布轨迹点，[启动文件](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker/blob/d313f8610195dc986caceff7a3616f63d7e6f31f/Controller/src/so3_quadrotor_simulator/launch/simulator_attitude_control.launch.py)连接[控制器](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker/blob/d313f8610195dc986caceff7a3616f63d7e6f31f/Controller/src/so3_control/src/NetworkControl.cpp)和[动力学模拟器](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker/blob/d313f8610195dc986caceff7a3616f63d7e6f31f/Controller/src/so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp)。控制器计算力与姿态，模拟器据此求四个旋翼的转速。FLYLAB 用 PX4 与 AirSim 替换了这段执行链路。

| 算法流程         | 事项                                                         |
| ---------------- | ------------------------------------------------------------ |
| 彩色与深度图配对 | [运行配置](../ros2_ws/src/flylab_flight/configs/yopo_tracker/yopo_tracker.yaml)指定两路相机和里程计。[追踪脚本](../ros2_ws/src/YOPO-Tracker/test_yopo_ros.py)以 0.05 秒的时间容差配对彩色图和深度图，按 B、G、R、深度的顺序组合为四通道图像。 |
| 移动目标预测     | 网络输出 `endstate_pred`、`target_pred`、`cost_pred`、`score_pred` 和 `time_pred`，分别表示候选终端状态、目标位置预测、轨迹代价、目标置信度和待解码的轨迹时长。定点 YOPO 选择 `score_pred` 最小的候选，追踪版用该字段判断目标是否可信。 |
| 跟随轨迹筛选     | [候选筛选](../ros2_ws/src/YOPO-Tracker/test_yopo_ros.py#L456)先保留置信度大于 0.9 的候选，再用扩展卡尔曼滤波器（EKF）筛选世界系目标观测，默认拒收距离参数为 2 m。多个候选通过时取代价最小者。若全部被拒，优先从未超过置信度阈值的候选中选择代价最低者，该集合为空时才在全部候选中取最低代价。回退结果标为无目标。 |
| 持续跟踪         | [轨迹更新](../ros2_ws/src/YOPO-Tracker/test_yopo_ros.py#L358)取决于目标历史和当前状态。正常跟踪使用选中候选的预测时长生成五次多项式。控制回调按 20 ms 步长采样，偏航优先指向可靠的 EKF 估计位置。 |

## 7. 原工程与 FLYLAB 的执行差异

### 7.1 两套 YOPO 的正常飞行与悬停

两套对照工程的控制回调都位于 `Controller/src/so3_control/src/NetworkControl.cpp`。定点版见本机 `/root/YOPO` 第 253 行附近，追踪版见 [第 274 行附近](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker/blob/d313f8610195dc986caceff7a3616f63d7e6f31f/Controller/src/so3_control/src/NetworkControl.cpp#L274)。

| 轨迹状态 | 两套 YOPO 对照工程 | FLYLAB |
|---|---|---|
| READY | 以期望加速度和偏航为主要输入，可选扰动估计补偿，通过 `pub_SO3_command` 生成力与姿态。该分支未直接使用期望位置、速度做误差反馈 | 由 PX4 执行位置和速度闭环，叠加速度与加速度前馈 |
| 非 READY，包括 EMPTY | 调用 `publishHoverSO3Command`，引入位置和速度反馈 | 两套 YOPO 消息直接进入公共跟踪器，沿用消息中的参考值，不按标志切换控制律 |

即使规划器给出相同的 P、V、A，两套系统也可能产生不同航迹。READY 回调不再叠加位置反馈，不代表整套系统开环。当前运动状态仍可参与下一轮规划，动力学模拟器也有自己的姿态控制。


### 7.2 对照仿真中谁来控制飞机

| 示例 | 轨迹点之后的处理 | 飞机状态如何更新 | 能用来判断什么 |
|---|---|---|---|
| EGO 理想跟踪 | `poscmd_2_odom` 生成参考对应的里程计 | 按指令更新状态 | 规划器是否产生连续可用的轨迹。无法据此评估电机饱和或实际跟踪误差 |
| EGO 动力学分支 | SO3ControlComponent 结合里程计生成力和姿态参考 | 四旋翼模拟器执行姿态控制并推进动力学 | 可观察该模拟器与控制器组合下的动态跟踪 |
| SUPER click_demo | PerfectDrone 用轨迹导数和偏航恢复理想运动状态 | 由理想状态反馈里程计，更新模拟点云 | 可单独考察地图、主备轨迹与重规划 |
| YOPO 定点与追踪对照工程 | NetworkControl 按标志选择加速度转换或位置反馈，发布 SO3Command | 四旋翼模拟器求旋翼转速并推进运动，状态返回传感器模拟或 Unity 渲染 | 可考察规划、执行、图像更新形成的闭环 |
| FLYLAB 四条链路 | 公共跟踪器转发参考，PX4 内部完成位置、速度和姿态控制 | AirSim 推进动力学，传感器数据返回规划器与飞控 | 可考察指定机型、PX4 参数、通信和传感延迟共同作用下的表现 |

**为什么独立仿真不一定需要 PX4？** 理想跟踪模型直接给出状态，动力学模型则可以配套实现从力、姿态到旋翼的控制。两类示例都有办法闭合反馈回路。这样便于单独检验规划器或减少仿真依赖。

两套 YOPO 对照工程还保留了 MAVROS 姿态推力发布接口。仿真中的 `SO3Command` 携带三维力向量与期望姿态。对接 PX4 的姿态接口使用四元数与归一化总推力。两种消息不能按字段直接复制。这些链接依赖与 FLYLAB 同级的两个本地工程。

## 8. SO(3) 与 PX4 如何分工

**先区分目标姿态和姿态控制。** 位置表示飞机在哪里，姿态表示机体朝向，位姿包含二者。外环回答“为了跟上轨迹，机体应往哪边倾、总推力多大”。姿态环根据目标与实测姿态计算目标角速度，角速度环再计算力矩，控制分配器将力矩和推力分到各电机。

SO(3) 是三维旋转群。PX4 是完整飞控栈，本身也使用四元数和旋转矩阵。比较两者时，具体比较的是**谁负责从轨迹参考算出目标姿态和总推力**。

### 8.1 三个可选择的控制入口

```mermaid
flowchart TD
    P["轨迹参考与状态反馈"] --> A["当前规划路径<br/>位置、速度、加速度与偏航"]
    P --> B["可选接口<br/>加速度与偏航"]
    P --> C["外部几何控制器<br/>位置速度反馈、重力补偿"]
    A --> D["PX4 位置环与速度环"]
    D --> E["PX4 加速度到姿态和推力"]
    B --> E
    C --> F["外部计算的四元数与总推力"]
    E --> G["PX4 姿态环、角速度环"]
    F --> G
    E -->|总推力| H["控制分配与电机输出"]
    F -->|总推力| H
    G -->|力矩| H
    style A fill:#dcf4ed,stroke:#21816b,color:#103a31
    style C fill:#fff1ce,stroke:#b87919,color:#392600
```

| PX4 接收的参考 | 位置和速度误差谁修正 | 谁计算目标姿态与推力 | 本项目现状 |
|---|---|---|---|
| 位置有效，同时提供速度和加速度 | PX4 | PX4 | 四套规划器共用 |
| 仅加速度与偏航 | 上游按需计算，PX4 不再补位置与速度反馈 | PX4 | PX4 支持，公共规划跟踪器未提供此选项 |
| 姿态四元数与归一化总推力 | 取决于外部控制律 | 外部控制器 | 手动遥控已具备，规划链路尚未调用 |

**通信方式与控制层级是两个选择。** MAVROS 和 uXRCE 都能传轨迹或姿态。切换 `tracker` 只替换传输实现。

| 接口 | PVA 指令 | 姿态与总推力指令 |
|---|---|---|
| MAVROS | `/mavros/setpoint_raw/local`，由 [setpoint_raw](../ros2_ws/src/mavros/src/plugins/setpoint_raw.cpp#L213) 转换 ROS 坐标 | [AttitudeTarget](../ros2_ws/src/flylab_control/src/offboard/px4_offboard_client_mavros.cpp#L184) → `/mavros/setpoint_raw/attitude`，忽略三个机体角速度字段，需核对 `thrust_scaling` |
| uXRCE-DDS | `/fmu/in/trajectory_setpoint`。客户端把 ENU 的 (东、北、上) 转为 NED 的 (北、东、下)，偏航换成 π/2 − ψ，偏航角速度取反 | [VehicleAttitudeSetpoint](../ros2_ws/src/flylab_control/src/offboard/px4_offboard_client_uxrce.cpp#L191) → `/fmu/in/vehicle_attitude_setpoint`，声明姿态层，FRD 机体系向上推力对应负 Z |

### 8.2 两套外环的输入与输出

**核心物理量相同，完整接口有差异。** 两套外环都能根据轨迹参考和实际运动状态，算出期望姿态与总推力。PX4 在飞控内部读取估计状态并传递结果，FLYLAB 的 SO(3) 由 ROS 2 节点提供状态，再通过姿态接口把结果送入 PX4。以下比较的是两套外环的计算边界，当前四条避障链路仍使用 PX4 外环。

#### 输入对照

| 类别 | 物理量 | PX4 位置外环 | FLYLAB 基础 SO(3) 外环 |
|---|---|---|---|
| 轨迹参考 | 期望位置、速度、加速度 | 位置闭环，速度和加速度逐级前馈 | 位置与速度误差并行反馈，叠加加速度前馈 |
| 航向参考 | 期望偏航角 | 参与姿态构造 | 参与姿态构造 |
| 航向参考 | 期望偏航角速度 | 传给姿态内环作前馈 | 基础函数不直接接收，遥控时由上层积分更新偏航角 |
| 状态反馈 | 实际位置、速度 | 飞控内部状态估计 | 调用方提供与参考同坐标系的状态 |
| 状态反馈 | 速度变化率 | 用于速度环微分项 | 基础控制律不使用 |
| 控制参数 | 悬停推力、最大倾角 | 飞控参数及可选的悬停推力估计 | 机型配置提供 |

#### 输出对照

| 物理量 | PX4 位置外环 | FLYLAB 基础 SO(3) 外环 |
|---|---|---|
| 期望姿态四元数 | 在飞控内部生成姿态设定值 | 输出 FLU 机体系到 ENU 世界系的旋转，由通信层转换 |
| 归一化总推力 | 多旋翼机体系推力向量的负 Z 分量表示向上推力 | 输出正的推力大小，由通信层按飞控约定编码 |
| 偏航角速度前馈 | 随姿态设定值传递 | 不单独输出 |

两条路径最终都由 PX4 姿态环跟踪目标姿态，角速度环计算力矩，控制分配器结合力矩和总推力生成电机指令。要比较两条路径的输出，应先统一坐标系和推力符号。

### 8.3 同一个参考点，两套外环怎么算

统一到同一世界坐标系。$p_d,v_d,a_d$ 是轨迹参考，$p,v$ 是实测或估计值。以下按单轴写出未限幅的平移反馈，省略滤波、离散化和起降逻辑。

#### PX4 与 SO(3) 外环流程对照

```mermaid
%%{init: {"flowchart":{"nodeSpacing":18,"rankSpacing":30,"curve":"basis"}}}%%
flowchart LR
    subgraph PX["PX4 外环 · 串级反馈"]
        direction TB
        LP["期望位置 − 实际位置"] --> LK["位置 P 控制"]
        LK --> LS["相加并限速"]
        LV["速度前馈"] --> LS
        LS --> LE["目标速度 − 实际速度"]
        LE --> LC["速度 PID"]
        LD["速度变化率"] -->|微分项| LC
        LC --> LA["合成期望加速度"]
        LF["加速度前馈"] --> LA
        LA --> LT["重力补偿、倾角与推力限制"]
        LT -->|方向| LQ["构造目标姿态"]
        LY["期望偏航角"] --> LQ
        LT -->|模长| LU["归一化总推力"]
        LQ --> LO["姿态四元数与总推力"]
        LU --> LO
    end
    subgraph SO["SO(3) 外环 · 并行反馈"]
        direction TB
        RP["期望位置"] --> RE["位置误差"]
        RM["实际位置"] --> RE
        RV["期望速度"] --> RW["速度误差"]
        RN["实际速度"] --> RW
        RE --> RK["乘以 kp"]
        RW --> RJ["乘以 kv"]
        RK --> RA["合成期望加速度"]
        RJ --> RA
        RF["加速度前馈"] --> RA
        RA --> RT["重力补偿与倾角限制"]
        RT -->|方向| RZ["期望机体 Z 轴"]
        RZ --> RQ["构造正交机体三轴"]
        RY["期望偏航角"] --> RQ
        RT -->|模长| RU["按悬停推力归一化<br/>并限制总推力"]
        RQ --> RO["姿态四元数与总推力"]
        RU --> RO
    end
    PX ~~~ SO
    style PX fill:#f3f8ff,stroke:#5085bc,color:#153453
    style SO fill:#fff9ee,stroke:#c39650,color:#50340e
    classDef common fill:#dcf4ed,stroke:#21816b,color:#103a31
    class LA,RA,LO,RO common
```

**PX4 串级控制。** [位置环和速度环](../px4.1.15.2/src/modules/mc_pos_control/PositionControl/PositionControl.cpp#L125) 先用位置误差修正目标速度，再对速度误差做 PID 控制并加入加速度前馈。微分项使用测得的速度变化率。
$$
v_{sp}=v_d+K_{pos}(p_d-p),\qquad e_v=v_{sp}-v
$$

$$
a_{PX4}=a_d+K_{vel}e_v+K_i\int e_v\,dt-K_d\dot v
$$

**SO(3) 控制器。** [So3Controller](../ros2_ws/src/flylab_control/src/controllers/so3/so3_controller.cpp#L28) 将位置与速度误差直接叠加到加速度前馈上。增益已经按质量归一化，若对照以牛顿计算力的控制器，需要先统一单位。
$$
a_{SO3}=a_d+k_p(p_d-p)+k_v(v_d-v)
$$

在 ENU 下令 $b=a_{SO3}+g e_z$。其方向给出期望机体 Z 轴。控制器用偏航参考构造水平机头方向，做叉乘得到正交的机体三轴，将旋转矩阵转换为四元数。在未触及限幅时，归一化总推力为 $u_T=u_{hover}\|b\|/g$。

**一个可复算的例子。** 飞机要保持高度并向东加速 3 m/s²。忽略阻力和跟踪误差，取重力加速度 9.81 m/s²，所需倾角约为 arctan(3/9.81) = 17°。为了在倾斜后仍托住飞机，总推力约为悬停的 1.046 倍。若悬停值为 0.5，在线性近似下需要约 0.523。这里的 17° 是目标倾角，实际倾转过程依然要靠姿态与角速度反馈完成。

若关闭积分与微分、忽略限幅，取 $k_p=K_{vel}K_{pos}$、$k_v=K_{vel}$，展开公式可得相同的平移加速度。这个等价关系只覆盖上述简化模型。下列差异仍会改变实际飞行。

| 差异 | PX4 v1.15.2 | SO(3) |
|---|---|---|
| 持续扰动与载荷变化 | 速度积分可补偿部分恒定偏差，有抗积分饱和处理，可按配置更新悬停推力 | 基础 PD 加前馈，无积分和扰动观测器。悬停值失配时可能出现稳态位置偏差 |
| 限制策略 | 速度、倾角、推力上下限和水平垂向推力余量共同作用 | 触及倾角上限时缩放非重力加速度，再限制归一化推力。速度限制依赖参考生成层 |
| 偏航与姿态 | [ControlMath](../px4.1.15.2/src/modules/mc_pos_control/PositionControl/ControlMath.cpp#L80) 用水平侧向轴与目标 Z 轴构造 X 轴，另传偏航角速度前馈 | 用目标 Z 轴与机头参考先构造 Y 轴，再求 X 轴。基础函数没有独立偏航角速度前馈输出 |
| 状态与失效 | 在飞控内部使用估计值，受飞行模式和估计有效性约束 | 调用方负责状态新鲜度、坐标一致性、接管与退出。退化输入返回空值，空值不能当作悬停指令 |
