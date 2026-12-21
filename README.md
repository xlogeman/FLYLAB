# FLYLAB —— PX4 + AirSim SITL 无人机仿真实验平台

WSL2 (Ubuntu 22.04) + ROS2 Humble，围绕 PX4 + Cosys-AirSim 做无人机自主飞行研究：感知建图、视觉惯导、避障规划与 offboard 控制

> **拿到分卷包复现环境的看 [§8 WSL 环境复现](#8-wsl-环境复现分卷包导入)**，其余部分与本机 WSL 开发流程一一对应

## 1. 工作区总体

| 目录 | 说明 |
|---|---|
| `ros2_ws/` | ROS2 工作空间，核心是 `src/flylab_flight`（飞行链路）、`src/flylab_vision`（视觉算法）、`src/flylab_gcs`（地面站），其余为算法移植包 |
| `Cosys-AirSim/` | UE 端仿真器 |
| `px4.1.15.2/` | PX4 SITL v1.15.2 源码 |
| `ORB_SLAM3_FIXED/` | ORB-SLAM3 运行时库 |
| `mavros/` 等 | MAVROS 通信栈 |
| `scripts/` | `env.sh`（环境总入口）/ `run-px4.sh` / `sync-airsim-ip.sh` |

## 2. 快速开始

```bash
# 1. 编译 (WSL 需限并行度)
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j2
cd ~/flylab/ros2_ws && colcon build --parallel-workers 2 && source install/setup.bash

# 2. 场景配置: configs/ 下对应 json 复制到 Windows 端 Documents\AirSim\settings.json，重启 UE
bash scripts/run-px4.sh                                # PX4 SITL (默认 none_iris)
bash scripts/run-px4.sh none_fucker_x450 --clean       # 指定机型 (--clean 清参数缓存)
bash scripts/sync-airsim-ip.sh                         # WSL IP 变了先跑这个

MicroXRCEAgent udp4 -p 8888
ros2 run mavros mavros_node --ros-args -p fcu_url:=udp://:14542@ -p tgt_system:=1

# 3. 启动链路 (跨主机需先 export PX4_SIM_HOST_ADDR=<AirSim IP>)
ros2 launch flylab_flight fly_ego.launch.py

# 4. 地面站 (工具栏一键起 PX4/链路/飞控，算法启停 / ArUco降落 / 日志框)
ros2 run flylab_gcs ground_station

# 5. 可略过 AirSim，绑定本机摄像头做视觉实验
usbipd attach --busid 1-8 --wsl ubuntu-22.04
```

## 3. flylab_flight

| 链路 | 一键启动 | 场景配置 | 说明 |
|---|---|---|---|
| 感知建图 | `depth_mapping.launch.py` | octomap 参数内联 | 深度图 → 点云 → 占据地图 |
| EGO 避障 | `fly_ego.launch.py` | `configs/ego_planner/` | RViz 点目标 → 规划 → PX4 跟踪，到达交还 QGC；`tracker:=mavros\|uxrce` |
| OpenVINS | `openvins_msckf.launch.py` | `configs/openvins/` | 双目 VIO，断桨联动启停 |
| VINS 单/双目 | `vins_mono/stereo.launch.py` | `configs/vins_*/` | VINS-Fusion 航迹 |
| ORB-SLAM3 | `orb_slam3.launch.py` | `configs/orb_slam3/` | 双目+IMU SLAM |
| FAST-LIO | `fast_lio.launch.py` | `configs/fast_lio/` | LiDAR-惯性里程计 |
| SUPER 避障 | `fly_super.launch.py` | `configs/super_planner/` | RViz 点目标 → 规划 → PX4 跟踪；`tracker:=mavros\|uxrce` |

（launch 均为 `ros2 launch flylab_flight <名>`）

**传感话题统一**：全部链路共用自研直连节点（`src/sensors/`，AirSim RPC 采集 + SimClockSync 统一时间轴）——`/airsim/cam/<名>/image_raw`（+ `/camera_info` 针孔内参与安装 TF）、`/airsim/imu/data_raw`（FRD）与 `/airsim/imu/data`（FLU）、`/airsim/odom`、`/airsim/lidar/points_raw`、`/airsim/gps`；官方 airsim_ros_pkgs wrapper（`/airsim_node/...` 命名）已不再被任何链路使用。

## 4. flylab_gcs

`ros2_ws/src/flylab_gcs`，按功能域分层：`main_window` 只做界面组装与轮询调度，业务细节在各模块

| 模块 | 说明 |
|---|---|
| `config/` | 全局配置包：`topics`(话题) / `commands`(命令) / `gimbal`(云台控制律) / `ui_ranges`(控件值域) / `registry`(算法/链路/机型注册表)，按域改对应子模块 |
| `main_window.py` | 主窗口：工具栏 + 右栏面板组装 + 33ms 轮询与按钮门控 |
| `ros_node.py` | ROS 节点 + 日志分流上屏 |
| `camera_grabber.py` | 视频源抓取线程（AirSim RPC / 摄像头 / 视频文件）+ 数字变焦 |
| `gimbal_controller.py` | 软件云台（世界系稳定）+ FOV + 航向跟随，独立 RPC 线程 |
| `vehicle_control.py` | 飞行控制线程：独立 RPC 会话（解锁/起飞/降落/悬停/返航/上锁） |
| `processes.py` | 子进程托管：独立进程组、SIGTERM→SIGKILL 整组回收 |
| `log_panel.py` | 日志框：缓冲批量渲染抗日志风暴 |
| `camera_widget.py` | 源菜单 + 播放控制条 + 云台方向键 |
| `video_label.py` | 等比显示 / 深度伪彩 / 拖拽框选 / 标注叠加 |
| `overlay.py` | 标注 schema 与分组解析 |

**工具栏**（下拉交互：点选项生效、再点取消）：
- **视频源**：UE 相机 / 本机摄像头 / 视频文件，展开菜单时重扫（热插拔可见）
- **PX4 SITL**：一键自动判型——按 AirSim 当前机型（BP_X050/X100/X300 → 对应 coax 机型；default/未同步/未知 → none_iris）启动对应 airframe，再点停止，输出接管进日志框
- **通信链路**（互斥）：uXRCE-DDS / MAVROS（**必须 14542 专属实例**，见 §7）
- **飞行控制**：解锁/起飞/降落/悬停/返航/上锁，经 AirSim API → PX4，需 RPC 已连通
- **接管控制**：视觉反控 / 手动遥控二选一（都走 offboard）；反控中可开遥控抢回

**数据门控**：算法/链路菜单项在数据未就绪时置灰——视频源无画面帧时图像算法不可启动（算法消费显示转发帧）；飞行链路按注册表 `needs` 声明的传感通道（`/airsim/*` 心跳，监视见 `sensor_monitor.py`）断流即置灰，悬停提示列出缺失通道；运行中的项始终可点（再点即停）。运行中的算法在画面数据断流持续 ~3.5s（1.5s 帧龄裕量 + 2s 持续判定）后自动停止并记日志（相机在 AirSim 中被移除/视频源失效时算法空等无意义，走与手动停止相同的收尾：清标注、联动取消反控）；运行中的飞行链路同理，按其 `needs` 声明的传感通道断流持续 ~3.5s 自动停止（SIGTERM 整个进程组），启动后需先见过全部依赖通道就绪才开始计断流（传感层兜底拉起的启动等待不算断流）。

**显示画面转发**：当前显示帧（深度伪彩除外）以 30Hz 原分辨率发到 `/flylab/display/image_raw`，算法节点订阅即处理「用户正在看的画面」；算法要吃原始话题用 `-p image_topic:=...` 覆盖。

**标注接口**（`overlay.py`）：按算法分组独立替换/清屏，坐标一律原图像素，停止前发空 items 清自己的组：

```json
{"algo": "yolo", "items": [
  {"type": "bbox",     "box": [x, y, w, h], "label": "car 0.92", "color": [0,255,0]},
  {"type": "point",    "point": [x, y],     "label": "..."},
  {"type": "polyline", "points": [[x,y]],   "close": true},
  {"type": "text",     "pos": [x, y],       "text": "..."},
  {"type": "image",    "pos": [x,y], "w": 640, "alpha": 0.45, "data": "<base64 JPEG>"}]}
```

**算法信息面板**：算法发 `{"src": "<key>", ...}` JSON 到 `/flylab/algo_info`，`panel_sections.SECTIONS` 注册字段表 + `config.ALGORITHMS` 加 `'panel'` 键即随算法显隐；稠密输出（深度/分割）可带 `"img"`（base64 JPEG）进分组顶部图片区。

**其他**：名字含 `depth` 的源自动伪彩（0.2~20m）；UE 断线自动重连只保留最新帧；相机需在 UE 端 `settings.json` 配置过（`configs/settings.json` 已含全部）；OpenCV 用 GTK 后端（勿装 pip 版 opencv-python，Qt 与 PyQt5 冲突）。

## 5. flylab_vision

算法库纯 OpenCV 不依赖 ROS，展示节点继承 `DisplayVisionNode` 基类只填算法差异，通信/启停/标注/诊断全在公共层：

```
flylab_vision/
├── include/common/               # DisplayVisionNode 基类 + 公共工具
├── include/marker/                # ArUco 检测 + IPPE_SQUARE 位姿
├── include/yolo/                 # 七个 YOLO 任务库接口（pimpl 隔离 onnxruntime）
├── include/control/              # PX4 执行层：offboard client 双链路（MAVROS / uXRCE）
├── src/marker/                    # aruco_node（检测展示）+ marker_landing_node（降落状态机）
├── src/yolo/<task>/              # 算法库 + 展示节点成对放置
├── thirdparty/onnxruntime/       # 预编译推理库（系统 OpenCV 4.5 DNN 不支持 yolo26）
└── models/<task>/                # 预训练权重
```

**新增算法**：建 `include/<算法>/` + `src/<算法>/`（算法库不碰 ROS）→ 节点继承 `DisplayVisionNode` 实现 `process()` / `clear_json()`，通信零编写 → CMakeLists 两行模板（参考 `yolo_obb_node.cpp`）→ `config.ALGORITHMS` 注册即出现在地面站下拉框（要上面板加 `'panel'` 键 + 发 `{"src": ...}` JSON，见 §4.1）。

**独立调试 CLI**：根目录 `python3 aruco_detector.py --image/--video/--camera/--gen`。

## 6. SITL 链路与端口分配

| 端口 | 用途 | 对端 |
|---|---|---|
| TCP 4560 | HIL 物理仿真链路 | UnrealEditor（Windows） |
| UDP 14580→14540 | onboard 实例 | **被 AirSim 控制通道抢占** |
| UDP 14582→14542 | **MAVROS 专属实例** | MAVROS `fcu_url:=udp://:14542@` |
| UDP 18570→14550 | GCS 实例 | QGC 等 |
| UDP 8888 | uXRCE-DDS（`tracker:=uxrce`） | MicroXRCEAgent |
| TCP 41451 | AirSim RPC API | airsim_sensor_* / flylab_gcs |

**坑：14580 会被 AirSim 抢占**——AirSim 以 1Hz 心跳先到先得抢占实例对端锁定，MAVROS 永远连不上。MAVROS 必须走 14582↔14542 专属实例；WSL 重启后跑 `scripts/sync-airsim-ip.sh` 更新 ControlIp。

## 7. 注意事项

- **改质量后**：同步重算 `MPC_THR_HOVER`，否则悬停漂移；settings.json 复制到 Windows 端 `Documents\AirSim\` 后重启 UE 生效
- **雷达配置**：`configs/fast_lio/settings.json` 为 GPU 雷达（`SensorType: 8`，对齐 Mid-360）；`configs/settings.json` 为 CPU 雷达（`SensorType: 6`，**必须 `LimitPoints: false`**，否则被 5000 点上限截断、帧内拼接错位且帧率掉到 ~1.7Hz）
- **雷达时间戳**：AirSim 点云是单时刻瞬时快照，统一填 `time = 1/rotation_hz` 并以 `LidarData.time_stamp` 标定 ROS 偏移；逐点合成时间会反向注入运动剪切导致漂移，勿改回
- **传感器时间轴**：IMU/LiDAR/odom 统一经 `SimClockSync` 映射到同一时间轴（`src/sensors/airsim_common.hpp`），bridge_super 去畸变、FAST-LIO 融合都依赖此约定
- **WSL 时钟漂移**：高负载下漂移可达秒级，timesyncd 步进纠偏会导致时间戳整体跳变（去畸变拖影/FAST-LIO reset），已用 chrony slew 模式根治；验证 `chronyc tracking` 的 System time 应为毫秒级
- **点云抗卡顿**：实时流不允许积压回放——发布 QoS `KeepLast(2) reliable`，下游 Queue Size 全部限深 1~2；GPU 雷达过滤跨卡顿帧（段时刻跨度 > 3× 扫描周期直接丢弃）。诊断：`ros2 topic hz` 的 min 为负 = 时钟被步进，max 飙秒级 = 发布端真断流

## 8. WSL 环境复现（分卷包导入）

完整环境已打成 WSL rootfs 分卷包，内含 Ubuntu 22.04 + ROS2 Humble + 全部依赖 + `ros2_ws/build`、`install/` 编译产物。拿到以下文件：

```
flylab-rootfs-20261208.tar.gz.part_00 ~ part_04   # 5 个分卷（4G×4 + 0.75G×1）
checksums.md5                                     # 分卷 + 合并文件的 MD5
merge.bat / merge.sh                              # 合并脚本（Windows / Linux）
README-合并说明.md                                 # 本节流程的独立详细版
```

### 8.1 合并分卷

所有分卷放在**同一个目录**：

- Windows：双击 `merge.bat`
- Linux / macOS / WSL：`bash merge.sh`

### 8.2 校验完整性

`merge.bat` 合并完成后会自动比对 MD5，显示 `MD5 verified OK` 即完整无损。
`merge.sh` 同理（自动执行 `md5sum -c checksums.md5`）。

手动校验时，合并出的 `flylab-rootfs-20261208.tar.gz` MD5 应为 `8664fea456a271b3929ec6119d9d5d83`：

- Windows：`certutil -hashfile flylab-rootfs-20261208.tar.gz MD5`
- Linux/macOS：`md5sum flylab-rootfs-20261208.tar.gz`
- 一键校验分卷+合并文件（在分卷目录执行）：`md5sum -c checksums.md5`，全部显示 `OK` 即完整

### 8.3 导入为 WSL 发行版

Windows PowerShell（管理员）：

```powershell
wsl --import ubuntu-22.04 D:\WSL\ubuntu-22.04 flylab-rootfs-20261208.tar.gz
wsl -d ubuntu-22.04
```

- 需已启用 WSL2（`wsl --status` 查看）；发行版名 `ubuntu-22.04` 和安装路径 `D:\WSL\ubuntu-22.04` 可自定义
- 导入后默认 root 用户，项目在 `/root/flylab`，`source /root/flylab/scripts/env.sh` 激活环境（ROS2 + install/ + Fast DDS SHM 配置）
- 包内含 `ros2_ws/build`，改代码后按 §2 增量编译即可（`colcon build --parallel-workers 2`），无需全量重编

### 8.4 UE 仿真器（Windows 侧，不在包内）

分卷包只含 Linux 侧（PX4 SITL + ROS2 + 地面站），UE 端仿真器需在 Windows 单独部署：

1. 安装 Cosys-AirSim 的 UE 项目 `BeimingSim`（需单独分发）
2. 本仓库 `configs/settings.json` 复制到 Windows `Documents\AirSim\`，重启 UE 生效
3. `ControlIp` 改为 WSL 可达的 IP；WSL 重启后 IP 会变，容器/发行版内跑 `scripts/sync-airsim-ip.sh` 同步（§7 的 14580 被抢占等端口坑同样适用）

之后按 §2 快速开始起 PX4 / 通信链路 / 地面站即可复现实验。

