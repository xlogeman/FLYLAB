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
| `payload/` | 外设面板：挂架/挂载/分离 + 属性订阅（灯具/枪械弹药与发射模式）+ 一次性动作（开火/停射/换弹等）+ 枪械发射模式切换（单发/连发/全自动），RPC 走独立服务线程 |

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

**其他**：名字含 `depth` 的源自动伪彩（0.2~20m）；UE 断线自动重连只保留最新帧；相机需在 UE 端 `settings.json` 配置过；OpenCV 用 GTK 后端（勿装 pip 版 opencv-python，Qt 与 PyQt5 冲突）。

## 5. flylab_vision

视觉算法库使用 OpenCV 和 ONNX Runtime，ROS 2 展示节点通过 `DisplayVisionNode` 处理图像、启停和标注。检测与分割共用 `YoloResultNode`，YOLO 追踪与 ORTrack 共用 `TrackNodeBase`。

地面站松开鼠标时只发布一次 ROI，追踪节点自动开始或切换目标。旧客户端的 `track_begin` 仍可重试待用框。点选、取消与框选共用每个节点的 `SelectionRequest`，以节点收到的最后一次有效选择为准。

四类节点各自持有独立的 `TrackingSession`（`include/track/tracking_session.hpp`），统一管理追踪器加载、选定、更新、重置和档位切换。检测与分割直接持有会话，通过无状态函数 `update_selection()` 保留原始实例索引，点选帧直接返回命中实例。独立 YOLO 追踪点选时直接把命中结果交给控制桥，下一帧开始关联。手动框选与 ORTrack 仍在初始化当帧更新。`TrackerRuntime` 负责加载、档位切换和降级重试。ReID 加载失败时，检测和分割回退轻量档，YOLO 追踪拒绝本次锁定并报告错误。ORTrack 在启动时注入模板追踪器，不响应 YOLO 档位。详见[回归测试说明](ros2_ws/src/flylab_vision/test/README.md)。

```
flylab_vision/
├── include/common/               # DisplayVisionNode 基类 + 公共工具
│   ├── annotation_builder.hpp    # 框、掩膜轮廓、文字与 ROI 标注
│   ├── yolo_model.hpp            # YOLO 检测与分割模型加载和设备日志
│   └── selection_request.hpp     # 点选、取消、框选与兼容重试请求
├── include/marker/                # ArUco 检测 + IPPE_SQUARE 位姿
├── include/detect/               # 检测接口与 COCO 类别表
├── include/segment/              # 分割接口与掩膜命中判断
├── include/track/                # 追踪会话、目标选择、档位与节点基类
│   ├── tracking_session.hpp      # 目标锁定与追踪状态
│   ├── track_panel.hpp           # 面板 JSON、缺失值和限频
│   └── track_control_bridge.hpp  # 云台和飞行控制适配
├── src/common/                   # 图像转换、检测与分割共用的 YOLO 推理会话和候选框解码
├── src/marker/                    # aruco_node（检测展示）+ marker_landing_node（降落状态机）
├── src/<task>/                   # detect、segment、track 等任务的算法实现与展示节点
├── thirdparty/onnxruntime/       # 预编译推理库（系统 OpenCV 4.5 DNN 不支持 yolo26）
└── models/<task>/                # 预训练权重
```

**新增算法**：建 `include/<算法>/` + `src/<算法>/`（算法库不碰 ROS）→ 节点继承 `DisplayVisionNode` 实现 `process()` / `clear_json()`，通信零编写 → CMakeLists 两行模板（参考 `yolo_obb_node.cpp`）→ `config.ALGORITHMS` 注册即出现在地面站下拉框（要上面板加 `'panel'` 键 + 发 `{"src": ...}` JSON，见 §4.1）。

追踪器的 `update(frame, candidates)` 接受 `TrackCandidates` 只读视图。检测与分割节点可直接传入具名的结果向量，ORTrack 无候选时传 `{}`。视图按原始顺序读取 `box`、`class_id`、`name` 和 `conf`，不持有图像或掩膜。调用期间源向量必须保持有效，不能将视图缓存到下一帧。匹配成功后用 `TrackState::detection_index` 回查当前帧实例，值为 -1 时没有对应候选。

### 5.1 检测、分割与追踪面板协议

地面站读取 `/flylab/algo_info` 上的 JSON。面板分组由 `src` 指定，画面标注分组由 `algo` 指定。检测节点的两个分组名不同。

| 节点 | 面板 src | 标注 algo | count 的含义 |
|---|---|---|---|
| yolo_detector_node | detect | yolo | 当前显示的目标数。锁定后为 0 或 1 |
| face_detect_node | face | face | 当前显示的人脸数。锁定后为 0 或 1 |
| yolo_pose_node | pose | pose | 当前显示的人数。锁定后为 0 或 1 |
| yolo_obb_node | obb | obb | 当前显示的旋转框数。锁定后为 0 或 1 |
| yolo_segment_node | seg | seg | 整帧检出的实例数，锁定后仍统计全部实例 |
| yolo_track_node | track | track | 常规帧为候选数量，强制刷新时为 0 |
| ortrack_node | track | track | 模板追踪不提供检测总数 |

人脸检测每帧用 SCRFD 检出全部人脸，选定后只显示匹配的人脸。FaceXFormer 在筛选后执行，因此即使任务张数为 1，也能点选置信度较低的人脸。未匹配时跳过下游任务，取消后恢复原张数设置。

姿态估计按人体框判断点击，重叠处优先选择较小的人体框。锁定后只显示选中人物的骨架和关键点统计，取消后恢复全部人物。画面编号对应面板列序，不能作为跨帧身份标识。

旋转框按倾斜矩形判断点击，重叠处优先选面积较小的框。每帧仍做全图检测，用水平外接框关联目标，标注及面板保留原框的中心、宽高和角度（`angle`，单位为度）。取消选定后恢复显示全部结果。

检测与分割的 `items` 最多包含置信度最高的三个可见结果。`area` 是百分比，检测按框面积计算，分割按掩膜非零像素数计算。

- `sel` 表示是否仍有选定目标，不能据此判断当前帧是否命中。目标暂时丢失时仍可为 1。
- `track_state` 使用 `IDLE`、`SELECTED`、`TRACK`、`LOST`、`SEARCH`。其中 `SELECTED` 表示框选待处理。追踪节点保留同值的旧字段 `state`，地面站优先读取 `track_state`。
- `perf` 是可选字段。`perf.requested_profile` 表示请求档位，`perf.profile` 表示当前生效档位。地面站默认发布 `standard`，独立运行默认使用 `enhanced`。ORTrack 不使用 YOLO 档位。
- 检测、旋转框、姿态估计、人脸检测和分割因 ReID 加载失败降至轻量档后，重发原档位会保留当前目标，下一次点中目标时重试一次。改选轻量档会取消重试。独立 YOLO 追踪节点加载失败时保持空闲，再次选定时重新加载。

### 5.2 头文件迁移

已移除下表左列的转发头和 `ReidTargetLock<T>` 别名。旧调用方请改用右列头文件及 `TrackingSession` 配合 `update_selection()`，直接调用 `make_tracker` 时还需包含 `track/tracker_factory.hpp`。自定义追踪器的 `update` 覆盖方法需改用 `TrackCandidates` 参数并重新编译。

| 旧路径 | 当前路径 |
|---|---|
| `common/target_lock.hpp` | `common/target_hit.hpp` |
| `segment/seg_target_lock.hpp` | `segment/mask_hit.hpp` |
| `common/reid_target_lock.hpp` | `track/target_selection.hpp` |
| `track/track_request.hpp` | `common/selection_request.hpp`（由节点生命周期锁保护） |
| `common/reid_selection.hpp`、`track/selection_params.hpp` | `track/tracking_config.hpp`（参数）、`track/profile_control.hpp`（档位订阅） |
| `common/track_node_base.hpp` | `track/track_node_base.hpp` |

面板状态序列化在 `track/tracking_status.hpp`。算法帧结果 `TrackState` 与接口 `ITargetTracker` 在 `track/target_tracker.hpp`。`src/track/target_motion.hpp` 和 `src/track/reid_encoder.hpp` 是内部实现，不随公共头文件安装。轻量档启动时不创建 ReID 编码器。其他档位通过 `ReidEncoder` 裁剪目标并提取 L2 归一化外观向量。检测、分割和 ReID 共用 `yolo::Session` 的 ONNX 推理和 RGB 输入转换，检测与分割等比补边，ReID 直接缩放裁块。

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
- **雷达配置**（均在 Windows 端 UE 的 `settings.json` 中维护，仓库不保留模板）：GPU 雷达 `SensorType: 12`，对齐 Mid-360；CPU 雷达 `SensorType: 6`，**必须 `LimitPoints: false`**，否则被 5000 点上限截断、帧内拼接错位且帧率掉到 ~1.7Hz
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
2. Windows `Documents\AirSim\settings.json` 中配置相机/传感器/机型 PhysicsParams（仓库不再保留 settings 模板，该文件为唯一配置源），重启 UE 生效
3. `ControlIp` 改为 WSL 可达的 IP；WSL 重启后 IP 会变，容器/发行版内跑 `scripts/sync-airsim-ip.sh` 同步（§7 的 14580 被抢占等端口坑同样适用）

之后按 §2 快速开始起 PX4 / 通信链路 / 地面站即可复现实验。


## BeimingSim 外设 SDK v1

新增设备请参阅[外设接入规范](docs/PayloadIntegration.md)，其中包含两端注册步骤、手电筒/枪械示例和验收清单。地面站外设面板已接入：挂载/分离管理、按类别订阅属性（灯具、枪械弹药遥测与发射模式）与一次性动作按钮（开火/停射/换弹，在途禁用、服务端 `DEVICE_BUSY` 兜底），动作/属性通道经 `PayloadService` 串行执行。枪械发射模式（`fire_mode`：单发/连发/全自动，标签沿用游戏惯例）经属性通道切换、以回读为准，全自动模式按下开火、松开发 `fire_stop`；连发一轮打完前再次触发由服务端以 `DEVICE_BUSY` 拒绝。弹药遥测在连射期间（枪械 `state` 为 `active`）与动作收尾后 1.5s 内以约 0.1s 快速轮询刷新，其余时刻 1s。

使用本仓库的 `Cosys-AirSim/PythonClient/cosysairsim`。
- 挂架管理接口负责查询、挂载和分离。调用 `simGetPayloadSlots(vehicle_name)` 直接取得挂架列表。旧服务端或未初始化的挂架可能缺少实例 ID，SDK 会补为空字符串，此时跳过设备控制。
- 设备控制接口使用 `vehicle_name` 和 `instance_id` 查询能力、读取属性、修改属性或执行动作。四个方法按 BeimingSim 的 `Docs/PayloadProtocol.md` 编解码，成功时返回 `data` 字典。换装后重新查询 `instance_id`，不要自动重放旧操作。

```python
import os
import cosysairsim as airsim

client = airsim.MultirotorClient(ip=os.getenv('PX4_SIM_HOST_ADDR') or '127.0.0.1',
                                 port=41451, timeout_value=3)
vehicle = 'PX4'
for slot in client.simGetPayloadSlots(vehicle):
    if slot['mounted'] and slot['instance_id']:
        instance = slot['instance_id']
        print(client.simGetPayloadCapabilities(vehicle, instance))
        print(client.simGetPayloadProperties(vehicle, instance))
```

- `simSetPayloadProperties(vehicle_name, instance_id, properties)` 接受属性字典。
- `simExecutePayloadAction(vehicle_name, instance_id, action, params=None)` 接受动作名及参数字典，省略参数时发送空对象。
- 默认外设没有注册专属能力。服务端拒绝操作时捕获 `airsim.PayloadError` 并检查 `error_code`。协议格式或版本错误抛出 `airsim.PayloadProtocolError`。超时、断连和服务端未提供对应方法等异常沿用 msgpackrpc。超时不代表动作没有执行。

在 flylab 根目录执行。离线测试无需 UE。联调脚本默认读取 `PX4_SIM_HOST_ADDR`，未设置时使用本机，可用 `--host` 指定 Windows 地址。只查询实际设备，用随机无效 ID 验证错误处理，不挂载或分离。空挂时跳过有效实例读取。

```bash
python3 scripts/test_payload_sdk.py -v
python3 scripts/test_payload_rpc.py --vehicle PX4 --port 41451 --timeout 3
```
