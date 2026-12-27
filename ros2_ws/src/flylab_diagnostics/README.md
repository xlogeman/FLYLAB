# flylab_diagnostics

## 代码分工与回归测试

- `src/flight_recorder.cpp` 负责组装、定时检查和启停。订阅回调和事件编号由同一个执行器串行处理。
- `src/logging/session.hpp` 负责会话目录、事件、触发服务和归档进程。`csv_writer.hpp` 负责通道、表头、写队列和收尾。关闭时先排空队列，再生成 summary.csv 和 CLOSED 标记。
- `src/telemetry/flight_telemetry.hpp` 负责订阅、状态变化和健康统计。`tracking.hpp` 计算指令与里程计的跟踪误差。
- `src/recorder/raw_recorder.cpp` 负责会话绑定和话题发现。`capture.hpp` 管理录制窗口，复用 RingBuffer 和 BagSink。
- `configs/common.yaml` 是共享默认值的来源。构建时由 `scripts/generate_defaults.py` 生成 C++ 头文件。修改后重新编译。默认 launch 不启动原始录制器，单独运行 raw_recorder 时默认 monitor，仍需指定 topics。

在 ros2_ws 目录加载 ROS 2 环境后执行

```bash
colcon build --packages-select flylab_diagnostics
source install/setup.bash
python3 src/flylab_diagnostics/test/run_all.py
```

测试入口依次运行所有 *smoke.py 和环形缓存 CTest。CSV 表头与 `test/csv_headers.json` 对照。碰撞测试使用模拟 RPC，实际飞行性能需另行验证。

## 快速开始

独立被动记录器。WSL 中首次构建及启动

```bash
cd /root/flylab
source scripts/env.sh
cd ros2_ws
colcon build --paths src/flylab_diagnostics
source install/setup.bash
ros2 launch flylab_diagnostics flight_recorder.launch.py
```

后续只需加载 /root/flylab/scripts/env.sh 并执行最后一行。可追加 root:=/tmp/flight_logs 改目录。按 Ctrl+C 收尾。默认每次在 /root/flylab/flight_logs/YYYY-MM-DD/HHMMSS 创建新会话，同秒启动追加编号。

- data/vehicle_state.csv 保存 /airsim/odom 的原始位姿和 twist，保留 frame_id 与 child_frame，未变换坐标。
- data/commands.csv 保存 pos_cmd_topic 的位置、速度、加速度、偏航、偏航率和消息原有轨迹编号。指令是否被 PX4 执行需要其他证据。
- data/sensors.csv 保留原有表头，按启用的 PointCloud2 话题记录宽×高及字节数，包含无效点，不保存点内容。
- events.csv 记录会话起止、各话题首次接收和源时间戳倒退。
- summary.csv 记录写入行数和写队列溢出数。CLOSED 表示正常关闭，INCOMPLETE 表示尚未完成。

elapsed_ns 为节点启动后的单调时间，interval_ns 为同一订阅两次回调间隔，首帧为 -1。receive_ros_ns 是回调时 ROS 时间，source_ns 是消息 header.stamp。核实两个时钟的映射前不要相减推断链路延迟。

使用 best effort 订阅，深度 20。后台写队列上限 8192 行，每秒刷新文件流。队列丢弃数不包括 DDS 丢包。进程被强制终止可能丢失尾部数据。

## 会话和公共事件（版本 1）

主记录器是唯一的实验目录创建者。即使 archive:=false，也会生成 session_info.json、events.jsonl 和 data/clocks.csv。启用归档时 session.json 和 summary.json 也包含 session_id。session_info.json 为固定身份和启动时间信息，结束状态以 CLOSED 或 INCOMPLETE 为准。

通过以下命令获取正在运行的会话（std_msgs/msg/String 内含 JSON）。订阅者使用可靠传输和 transient_local，晚启动也能收到当前状态。

```bash
ros2 topic echo /flylab/diagnostics/session --qos-durability transient_local --once
ros2 topic echo /flylab/diagnostics/events
```

每个会话会发布 active、stopping 和 closed（或 failed）。进程强制退出时可能没有结束通知。多个记录器共用输出话题，订阅者按 session_id 筛选，以 directory 定位文件。启动终端打印对应会话的手动触发命令，复制执行即可。也可把 trigger_service 字段代入：

```bash
ros2 service call /flylab/diagnostics/<session_id>/trigger std_srvs/srv/Trigger '{}'
```

服务返回 MANUAL_TRIGGER 的事件编号，表示主记录器收到触发请求。原始消息保存结果请检查 event 模式的 manifest.json。events.jsonl 为结构化历史，events.csv 保留原三列。实时事件流采用 reliable、volatile，晚订阅者需要从文件补读历史。event_id 在单次会话内从 1 递增。每行含 session_id、event_id、elapsed_ns、ros_ns、source、type、topic、severity 和 data。COLLISION 的 data.collision_csv 是 collisions.csv 中从 sim_ns 起的 CSV 字段。PX4 的 FAILSAFE 与 FAILSAFE_CLEAR 来自 VehicleStatus.failsafe。传感器首次收到后，按秒检查静默是否达到 1 秒，连续静默只发一次 SENSOR_TIMEOUT，恢复时发 SENSOR_RECOVERED。规划指令不使用这一规则。

外部算法可向会话的 event_input 发送 std_msgs/msg/String，内容如下。最大 16 KiB，类型限定 ALGO_ 前缀和大写字母、数字、下划线，severity 取 info、warning 或 error。错误会话及非法消息丢弃。

```json
{"session_id":"替换为当前会话编号","source":"example","type":"ALGO_TEST","severity":"info","data":{"sample":1}}
```

同一 WSL 实例内的 Python 进程可用 time.monotonic_ns() 减 steady_origin_ns 得到实验相对纳秒。启动锚点 anchor_elapsed_ns、anchor_wall_ns、anchor_ros_ns 和 clocks.csv 的周期采样用于对齐系统时间和 ROS 时间。事件时间取主记录器观测时刻。仿真和 PX4 原始时间仍单独保留，不能假定已与本机同步。纳秒整数请使用 64 位精度解析。

## 原始消息监测与连续录制

默认 launch 不启动 raw_recorder。先启动普通记录器，在同一 WSL 实例、同一 ROS 域的另一个终端加载工作空间，按需运行

```bash
ros2 run flylab_diagnostics raw_recorder --ros-args -p 'topics:=[/airsim/odom,/airsim/lidar/points_raw]'
```

另开终端查看实时接收统计

```bash
ros2 topic echo /flylab/diagnostics/raw_status --once
```

topics 为非空字符串数组，允许重复项并自动去重。只接收列出的消息，订阅本身会增加 DDS 负载。默认 mode:=monitor 仅监测，不落盘。未收到会话前只等待；发现多个主记录器时，建议启动时追加 -p session_id:=实际会话编号 选择目标。绑定后不切换会话，主记录器停止或从 ROS 图消失时退出。

### 环形缓存（仅内存）

在第二个终端使用以下命令替代监测命令。buffer 模式不写原始消息文件，也不会响应碰撞或手动触发。关闭后历史释放，需要留存数据请使用 continuous。

```bash
ros2 run flylab_diagnostics raw_recorder --ros-args \
  -p mode:=buffer -p pre_event_sec:=10.0 \
  -p max_buffer_mb:=512 -p max_topic_mb:=0 -p max_buffer_messages:=65536 \
  -p 'topics:=[/airsim/lidar/points_raw,/airsim/odom]'
```

以上为缓存参数默认值。pre_event_sec 是浮点秒数，按接收时的会话单调时间计算。新消息到达和每次状态更新（约 0.5 秒）都清理超时消息。单话题容量 max_topic_mb 为 0 表示共用总预算，正数表示每个话题各自的上限。先淘汰该话题最旧的消息，再按全局接收顺序淘汰，直到总容量和消息数均满足限制。超大单条消息直接拒收，不清空有效历史。容量按序列化缓冲区 capacity 以 MiB 计，不包含 DDS、索引和元数据等开销，进程实际内存可能更大。

查看 /flylab/diagnostics/raw_status 的 buffer 与 topics 下各话题的 buffer。messages 和 bytes 为当前缓存量，peak_bytes 为全局峰值，span_s 为保留消息的首尾时间差，空缓存不提供该值。expired 为正常时间过期数，evicted 为容量或条数淘汰数，oversized 为超限单条拒收数，均不统计订阅前已经丢失的消息。窗口包含所有话题，包括低频静态消息，超时后没有特殊保留。

测试可在 ros2_ws 目录运行 ctest --test-dir build/flylab_diagnostics -R ring_buffer --output-on-failure 和 python3 src/flylab_diagnostics/test/buffer_smoke.py。

### 事件触发录制

先启动主记录器，碰撞采集需要 collision:=true 或 profile:=super。第二个终端加载相同工作空间。主记录器使用自定义 root 时，给下面命令追加相同的 -p root:=路径。

```bash
ros2 run flylab_diagnostics raw_recorder --ros-args \
  -p mode:=event -p pre_event_sec:=10.0 -p post_event_sec:=3.0 \
  -p max_buffer_mb:=512 -p queue_mb:=64 \
  -p 'triggers:=[COLLISION,MANUAL_TRIGGER]' \
  -p 'topics:=[/airsim/lidar/points_raw,/cloud_registered,/airsim/odom,/planning/pos_cmd]'
```

默认触发类型为 COLLISION 和 MANUAL_TRIGGER，可替换为 FAILSAFE、SENSOR_TIMEOUT 或选定的 ALGO_* 事件。只接收绑定会话之后的实时事件，按事件编号去重。窗口基于主记录器收到事件时的 elapsed_ns，原始消息按 raw_recorder 的接收时刻筛选。碰撞报告可能晚于物理接触，原始仿真时间见 collisions.csv。等待 raw_status 中 state 为 active 且目标话题有消息，再执行主记录器打印的手动触发命令。

平时只保留环形缓存。触发后将已有历史按时间顺序写入 recorder/event_1/bag，继续采集到窗口截止。采集期间的新触发沿用同一包并延长截止时间；上一采集结束后重新编号，即使两个前置窗口有交集也会分别保存。raw_status 的 captures 表示已启动的采集次数，capturing 表示是否正在采集。

每个 event_N/manifest.json 保存事件编号列表 capture.events、请求区间 from_ns 和 until_ns、触发时缓存统计及快照条数。first_elapsed_ns 和 last_elapsed_ns 是实际写入边界。post_truncated 表示提前退出，history_limited 表示预热时间不足或历史窗口内发生过缓存淘汰。上述情况、空包或实时队列丢弃都会标记 partial。closed 不能证明每个话题都持续有数据，仍需检查 metadata.yaml 和通用时序日志。历史快照共享消息内存，写入滞后时快照仍持有已从环形缓存淘汰的消息，规划内存时应为额外一份历史窗口和实时队列预留空间。

在 ros2_ws 运行 python3 src/flylab_diagnostics/test/event_smoke.py 可验证事件过滤、扩展窗口、提前停止与 ROSBag2 读回。

### 连续写入

需要保存原始消息时，在第二个终端使用以下命令代替监测命令。

```bash
ros2 run flylab_diagnostics raw_recorder --ros-args \
  -p mode:=continuous -p queue_mb:=64 \
  -p 'topics:=[/airsim/odom,/airsim/lidar/points_raw]'
```

主记录器若指定了自定义 root，第二个终端也要追加相同的 -p root:=路径。节点核对本地 session_info.json 和 INCOMPLETE 后创建 recorder/continuous_1/，同一会话内再次录制会递增编号。bag/ 保存 SQLite3 格式 ROSBag2（metadata.yaml 和 db3），manifest.json 保存会话编号、时间基准、队列上限、写入数和丢弃数。消息内容及 header 原样保留，bag 接收时间减 bag_epoch_ns 得到与 CSV 对齐的 elapsed_ns。QoS 元数据取首次写入时的发布者配置。

可单独在第二个终端按 Ctrl+C 停止录制，或结束主会话。等 raw_recorder 退出再读取 bag，主会话 CLOSED 不代表 bag 已写完。manifest 的 closed 表示写入器正常关闭，partial 表示录制不完整，failed 表示写入异常。进程异常中止时可能停留在 recording。queue_mb 限制待写序列化消息容量（MiB），最多 8192 条，不含 DDS、在写消息和 SQLite 内存。队列丢弃数不包含 DDS 丢包。

### 磁盘保护及中断恢复

主记录器启动前和运行中（约每秒异步检查，下一次轮询处理结果）管理 root 下的日志。超过阈值后仍可能写入队列和收尾文件，属于软上限。停止的是诊断录制，飞控独立运行。未启动时不清理。

| launch 参数 | 默认值 | 行为 |
|---|---:|---|
| max_logs_mb | 20480 | 按文件逻辑长度统计整个目录，达到上限按关闭时间从旧到新清理整次实验，仍超限则拒绝启动或停止 |
| keep_days | 1 | 正常关闭满 24 小时后清理整次实验（含原始录制） |
| raw_keep_days | 1 | 从 CLOSED 算起满 24 小时清理原始录制，若整次实验同时到期则一并清理 |
| host_mount / host_free_mb | /mnt/d / 30720 | 此机 Ubuntu 虚拟磁盘在 D 盘。WSL 下挂载缺失或空间不足时停止，迁移后须修改挂载点。0 关闭宿主检查 |
| min_free_mb | 5120 | 日志所在文件系统预留空间，launch 同时传给两个记录器 |

天数设 0 只关闭相应的到期清理，目录配额仍然有效。所有容量参数按 MiB。仅管理带 .flylab-managed 标记、身份匹配、正常关闭满 5 分钟的新实验。旧版、未结束、含异常录制或符号链接的实验不自动清理，仍计入容量。重要实验在会话目录内创建空文件 `KEEP` 即可锁定，例如在该目录执行 `touch KEEP`。请勿把额外资料放在受管理的实验目录内。清理不可撤销，WSL 删除文件也不保证 Windows 虚拟磁盘立刻缩小。

continuous 和 event 均使用 SQLite resilient 配置。raw_recorder 参数 -p min_free_mb:=5120 表示在打开 bag 及每次写消息前检查目标文件系统的可用空间，默认预留 5 GiB。-p max_payload_mb:=5120 默认限制每个 bag 的消息载荷为 5 GiB，0 表示不设单包序列化数据量上限，正整数表示上限（MiB）。实际文件还包含索引和日志开销，其他写入进程也会占用空间。WSL 内可用容量不代表 Windows 宿主盘剩余容量。阈值是录制保护措施，不能保证文件系统绝不写满。

触限后停止整个 raw_recorder（退出码 1），不删除旧日志，不影响主记录器。manifest.json 中 stop_reason 为 low_disk_space 或 payload_limit，记录 disk_available_bytes、payload_bytes 和 storage_limited。空间不足可能在创建 bag 前触发，此时只有清单。释放空间后可在原会话中重新启动 raw_recorder。

在加载工作空间后运行以下命令，替换实际目录。第一条只检查状态，第二条在独立目录重建一个包。

```bash
ros2 run flylab_diagnostics recover_bag.py /path/to/session
ros2 run flylab_diagnostics recover_bag.py /path/to/session/recorder/event_1 --recover
```

active 表示目录锁仍被占用，interrupted 表示清单停在 recording 且锁已释放。无锁协议的旧录制不支持自动恢复。仅处理本项目单个 bag_0.db3 的格式。工具复制数据库和可用事务日志，校验 SQLite、重建 metadata.yaml、逐条读回核对条数。默认在原录制目录旁新建 recovered_*/，可用 --output 指向已有的其他目录。恢复前检查目标空间至少为源文件总大小两倍加 --min-free-mb（默认 5120 MiB）。成功后生成 recovery.json。失败可能留下未完成的副本。原始文件不被改写，未提交的数据、丢包和损坏数据库不保证可恢复。

在 ros2_ws 运行 python3 src/flylab_diagnostics/test/storage_smoke.py 可在隔离域 88 对临时录制器测试触限、强制终止和副本恢复。

用 ros2 bag info 查看 bag/ 目录。回放包含控制指令的日志前须使用与飞行系统隔离的 ROS 域。在 ros2_ws 下执行 python3 src/flylab_diagnostics/test/bag_smoke.py 可用本机测试域 91 验证录制、读回及回放。

约每 0.5 秒检查发布端和发布 JSON 状态。等待发布者时显示 waiting，建立订阅后显示 subscribed，收到消息后显示 receiving。messages 与 serialized_bytes 是跨重连累计值，字节数取订阅回调中序列化缓冲区的长度，可能含对齐填充。last_elapsed_ns 是最近一次接收相对于会话起点的时间。发布者存活但停发时通过 elapsed_ns 与 last_elapsed_ns 的差值判断静默。

所有发布者都支持 reliable 或 transient_local 时才选择对应策略，否则采用 best_effort 或 volatile。历史深度为 5。发布端消失后标记 offline 并等待恢复。重订阅可能再次收到静态消息。每个话题在一个会话内锁定首次成功订阅的类型，出现不一致时标为 type_conflict 并暂停，类型恢复后重试。自定义消息需在当前环境安装 C++ 类型支持库，订阅失败显示 subscription_error。

在 ros2_ws 下运行 python3 src/flylab_diagnostics/test/raw_smoke.py 可在本地测试域 92 验证订阅流程。

## 实验配置

### 里程计与规划指令话题

`odom_topic` 默认订阅 `/airsim/odom`（nav_msgs/msg/Odometry），`pos_cmd_topic` 默认订阅 `/planning/pos_cmd`（quadrotor_msgs/msg/PositionCommand）。可在 profile 顶层设置，也可用 launch 参数或直接运行节点时的 ROS 参数覆盖。两个话题必须不同。跟踪误差要求位置、速度和偏航使用一致的世界坐标约定，切换话题不会自动变换坐标系或转换消息类型。

EGO-Planner 默认 drone_id 为 0，记录器可单独启动如下。

```bash
ros2 launch flylab_diagnostics flight_recorder.launch.py pos_cmd_topic:=/drone_0_planning/pos_cmd
```

在 YAML 的 recorder.topics 列表中，`'@odom_topic'` 和 `'@pos_cmd_topic'` 分别引用以上配置。super_debug 同步两者，lidar_record 同步里程计。显式传入 raw_topics 时以指定列表为准。会话身份和归档记录配置的话题名，额外使用 ROS 重映射时保留重映射前的配置名。规划指令允许间歇发布，不触发传感器静默告警。

### 预设配置

启动时按 configs/common.yaml、configs/profiles/<名称>.yaml、显式 launch 参数的顺序合并，同一字段以后者为准，话题列表整体替换。省略 profile 时选择 default。当前支持以下配置。

| profile | 点云统计 | SUPER 配置快照 | 碰撞采集 | 原始录制 |
|---|---|---|---|---|
| default | 关 | 关 | 关 | 关 |
| manual | 关 | 关 | 关 | 关 |
| super | 原始雷达和配准点云 | 开 | 开 | 关 |
| super_debug | 原始雷达和配准点云 | 开 | 开 | 事件触发 |
| lidar_record | 关 | 关 | 关 | 连续 |

super 和 super_debug 会读取并清除 AirSim 的碰撞标志，其他程序需要该标志时请追加 collision:=false，此时仍可手动触发。选择配置不会启动飞行算法。

```bash
ros2 launch flylab_diagnostics flight_recorder.launch.py profile:=super_debug
ros2 launch flylab_diagnostics flight_recorder.launch.py profile:=lidar_record
ros2 launch flylab_diagnostics flight_recorder.launch.py raw_mode:=event raw_topics:=/airsim/odom pre_event_sec:=5 post_event_sec:=2
```

以上命令任选一条。启用原始录制后，launch 为两个记录器指定相同的 session_id 和 root，无需在第二个终端重复启动。等待 raw_recorder 输出 Attached 和目标话题后再开始实验，订阅建立前的事件不会补录。退出后检查 recorder/ 下各次录制的 manifest.json。

super_debug 默认缓存原始雷达、配准点云、里程计和规划指令，碰撞或手动触发时保存前 10 秒和后 3 秒。缓存上限 512 MiB，高流量时可用历史会缩短。lidar_record 连续保存原始雷达和里程计。默认预留磁盘空间 5120 MiB。

recorder 按子字段合并，mode 和 topics 的启动参数分别为 raw_mode 和 raw_topics，其余沿用子字段名称。多个话题或 triggers 用逗号分隔。raw_mode:=off 关闭原始录制，cloud_topics 只控制点云统计。归档开启时可在 configs/effective_config.yaml 查看生效参数。

```bash
ros2 launch flylab_diagnostics flight_recorder.launch.py profile:=manual
ros2 launch flylab_diagnostics flight_recorder.launch.py profile:=super
ros2 launch flylab_diagnostics flight_recorder.launch.py profile:=super collision:=false cloud_topics:=off
```

archive 开启时，configs/effective_config.yaml 保存本次启动配置，session.json 和两份摘要记录 profile 名称。archive:=false 会一并关闭快照和自动摘要。直接运行 flight_recorder 可执行文件会绕过 launch 配置加载，归档标记为 direct。

自定义实验时在源码 configs/profiles/ 下增加 YAML 文件，沿用 common.yaml 中的字段，字符串 "off" 要带引号，cloud_topics 使用 YAML 列表，空列表表示不订阅。host 为 auto 时读取 PX4_SIM_HOST_ADDR，缺省回退本机。修改后重新构建并加载工作空间，使用 profile:=文件名（不含扩展名）。现有命令行参数仍可单独使用。

## 可选点云监控和算法配置归档

设置 `archive:=true`（默认）后，可用 `algorithm_archive` 选择一种配置归档方式。记录器只读观察本机进程，不启动算法。

| 参数值 | 识别依据 | 归档内容 |
|---|---|---|
| `off` | 不匹配算法进程 | 只保留通用归档 |
| `super` | fsm_node 的 --params-file | ROS 参数 config_name 指向的 YAML |

```bash
ros2 launch flylab_diagnostics flight_recorder.launch.py algorithm_archive:=super
```

每个匹配进程首次观察时采集一次。相对路径按该进程的工作目录解析。配置副本保存在会话的 `configs/planner_*.yaml` 或 `.yml` 中，来源和校验值见 `session.json` 的 configs 字段。未发现匹配进程时没有算法快照。多个同类实例可能同时被采集，不按 ROS 域或无人机编号区分。仅保存配置文件，不保存模型权重或运行期间的参数变化。

### 扩展归档适配器

在 `scripts/flylab_archive_adapters/` 新增一个 Python 模块，文件名采用小写字母开头的字母、数字和下划线组合。文件名即参数值，`off` 保留，以下划线开头的辅助文件不注册。模块提供进程名字符串 `PROCESS`（Linux /proc/PID/comm）和函数 `config_paths(proc)`。后者接收进程目录 Path，返回 YAML 路径的可迭代对象。只安装可信模块。

重新构建并执行 `source install/setup.bash` 后即可使用新名称。launch 拒绝未知名称。绕过 launch 直接运行主节点时，归档器将未知名称或适配器异常写入 session.json 的 errors，继续采集通用数据。

### 点云与 SUPER 示例

默认配置使用 cloud_topics:=off 和 algorithm_archive:=off。普通飞行不创建点云订阅，不读取 SUPER 参数文件。未选择的话题不计入 timing.csv 和摘要。原有日志无需迁移。

单独监控雷达或恢复先前两路统计及 SUPER 配置快照

```bash
ros2 launch flylab_diagnostics flight_recorder.launch.py cloud_topics:=/airsim/lidar/points_raw

ros2 launch flylab_diagnostics flight_recorder.launch.py \
  cloud_topics:=/airsim/lidar/points_raw,/cloud_registered algorithm_archive:=super
```

cloud_topics 接受逗号分隔的 PointCloud2 话题，可只选 /cloud_registered 或使用自定义名称。启用后仍会接收完整消息，仅保存统计。algorithm_archive:=super 仅在 archive:=true 时扫描 fsm_node 的配置，不会启动算法。session.json 保留选定的话题及归档模式。碰撞采集仍需单独选择 collision:=true。

## 时序和负载

### 飞行摘要

默认归档开启时，正常关闭后自动生成中文 summary.txt 和机器可读的 summary.json。原 summary.csv 继续记录写入行数和队列丢弃数。长会话可能在记录器退出后继续后台生成，出错可检查 summary.stderr。关闭归档或需要重算时，加载工作空间后指定含 CLOSED 标记的单次会话目录运行

```bash
ros2 run flylab_diagnostics summarize.py /root/flylab/flight_logs/YYYY-MM-DD/HHMMSS
```

重算只替换两份摘要。记录时长包括地面等待，速度按有效样本平均。航程累计 ENU 三维相邻点距离，排除源时间无效、回退、重复、接收或源间隔超过 0.5 秒的区间，仍可能受定位跳变影响。接收频率以总接收数除以窗口总时长，P95/P99 取所有有效原始样本的最近秩。跟踪统计排除 stale=1，未按 Offboard 时段过滤。CPU 统计排除不足半秒的窗口。飞控状态按话题保留首条及变化。碰撞数量是收到的报告数，未启用、离线或漏采时不能据此判断未碰撞。空指标以 — 或 null 表示。

### 实验归档

默认 archive:=true。独立助手保存 session.json 和 configs/，不修改运行参数。project 默认 /root/flylab。settings:=auto 在 /mnt/c/Users/*/Documents/AirSim 下只有一个 settings.json 时复制，支持指定绝对路径或 settings:=off。快照可能含本机网络信息，分享前检查。

session.json 含起止系统时间（纳秒）、Git 提交及工作区修改标记、ROS 环境、记录器参数和本机观测到的进程。仅在进程可读时采集 PX4_SIM_MODEL、PX4_SYS_AUTOSTART。进程可能属于其他实验。AirSim 文件和 PX4 的起止 parameters.bson 是磁盘快照，不保证等于全部内存参数。缺失项检查 errors。CLOSED 仅指 CSV 收尾，归档完成应检查 end_ns。

ulogs 按路径列出 SITL rootfs/log 下符合 ULog 文件头的候选。px4_fd 表示会话中曾观测到 PX4 打开该文件，mtime_only 仅表示修改时间落在会话内。open_at_check 反映结束检查时是否仍被 PX4 打开。短时打开可能未采到，多机并行时需核对。仅保存索引，不复制或移动 ULog，删除原文件前自行保留所需日志。可在 ros2_ws 运行 python3 src/flylab_diagnostics/test/archive_smoke.py 验证。

### 通用飞控与跟踪数据

记录器自动监听 MAVROS 和 uXRCE-DDS，按 topic 区分来源。空字段表示消息没有提供相应值。elapsed_ns 为记录器本地单调时间，receive_ros_ns 为接收时 ROS 时间。source_stamp 原样保留 MAVROS 消息头时间（ns）或 PX4 消息 timestamp（us），不能跨时钟直接相减。无发布者时对应文件仅有表头。

- data/px4.csv 保存 /mavros/state 的连接、解锁、模式和系统状态，以及 /fmu/out/vehicle_status 的解锁状态、导航模式编号和 failsafe。events.csv 首次接收和状态改变时标记 PX4_STATE_CHANGE。uXRCE 无连接字段，不能把无消息理解为已上锁。
- data/estimates.csv 分行保存 MAVROS 本地位姿和速度（ENU），以及 PX4 本地位置、速度、有效位和姿态（NED）。四元数按 x,y,z,w 排列。不同来源的原点可能不同。
- data/setpoints.csv 保留 MAVROS setpoint_raw/local 和 target_local（有回传时）、/fmu/in/trajectory_setpoint。按 coordinate_frame、type_mask 和 NaN 识别生效分量。last_cmd_seq 是接收时最近的规划指令编号，连续相同表示期间未见新规划指令，不能证明跟踪器复用了缓存。输入话题也不能证明飞控已执行。
- data/tracking.csv 从第一条 pos_cmd_topic 指令开始，每条 odom_topic 消息 对应一行，以最近收到的指令做零阶保持，按本项目 world ENU 比较。cmd_seq 对应 commands.csv 的本地序号。cmd_age_ms 按接收时间计算，超过节点参数 cmd_stale_ms（默认 200）标记 stale=1，仅作分析提示。未按飞行模式过滤，分析时应选择实际规划接管时段，排除陈旧指令。没有做延迟补偿或源时间插值。
- 误差为实际减期望。along_m 与 lateral_m 分别沿期望水平速度方向和左侧投影，水平速度不超过 0.001 m/s 时留空。vertical_error_m 向上为正，yaw_error_rad 包裹至 ±π。位置和速度总误差为三维模长。

在 ros2_ws 目录运行 python3 src/flylab_diagnostics/test/flight_smoke.py 可在域 96 的测试话题上验证两条链路。

### 每秒统计

每秒记录一个窗口，正常退出时追加最后一个短窗口。elapsed_ns 为窗口结束时刻，window_ns 为实测时长。分析频率和 CPU 峰值时留意过短的尾窗。

- data/timing.csv 每个订阅每窗一行。count 和 hz 表示收到的消息数和接收频率。silence_ms 为距上次回调的时间，从未收到时留空。max_interval_ms 为本窗内结束的最大回调间隔，可跨窗。停发时仍写零频率，持续断流看 silence_ms。
- backwards 统计源时间戳回退次数。missing_stamp 统计源时间或接收 ROS 时间非正的样本，这些样本不计入分位数。offset_p50_ms、offset_p95_ms、offset_p99_ms 是接收 ROS 时间减源时间的有符号差值，按窗取最近秩分位数。低频话题的 P99 常等于最大值。
- 原始雷达时间戳对应扫描开始，bridge_super 输出对应扫描结束。差值可能包含扫描时间、时钟偏移、传输和回调等待。不要用两路分位数相减估算配准耗时。
- data/system.csv 记录 WSL 内 /proc/stat 的 CPU 忙碌百分比（iowait 计入空闲）、记录器进程 CPU 百分比（单核为 100%）、WSL 可用内存、记录器常驻内存（KiB）、采样时待写队列长度及累计溢出行数。不可用的指标留空。Windows 侧 UE 和 GPU 负载不在采集范围内。

加载工作空间后运行 python3 src/flylab_diagnostics/test/smoke.py（工作目录 ros2_ws）。测试使用本机域 97 和独立测试话题，临时目录自动清理。
## 可选碰撞采集

在已加载工作空间的 WSL 终端执行

```bash
ros2 launch flylab_diagnostics flight_recorder.launch.py collision:=true vehicle:=PX4
```

默认关闭。host 默认取 PX4_SIM_HOST_ADDR，未设置时使用 127.0.0.1，port 默认 41451。vehicle 是 AirSim settings.json 中的车辆名称。当前 Cosys-AirSim 的 simGetCollisionInfo 会清除 has_collided，同一车辆仅应有一个读取者。首次返回可能包含启动前残留接触。独立进程每次请求完成后等待 50 ms，离线后约 1 秒重试。两次轮询间多次碰撞可能只保留最后一次，离线期间无法保证完整。相同物体相同非零时间戳去重，连续报告的本机与仿真间隔都小于 0.5 秒时合并，短时间二次撞击可能被合并。起降接触也记录。

events.csv 记录启用、连接、掉线和 COLLISION。data/collisions.csv 中 sim_ns 为 AirSim 原始仿真时间，elapsed_ns 和 receive_ros_ns 对应记录器收到报告的时刻。impact 和 position 分别为接触点与机体位置（本地 NED 米），normal 为接触法线，depth_m 为穿透深度。object_id 是 UE 模板值，可能不唯一。latest_speed_mps 为收到报告时最近一条 /airsim/odom 的速度模长，odom_receive_age_ms 为该里程计回调距今时长，无里程计留空。该速度可能已经受撞击影响。rpc_ms 为单次查询往返耗时。

在 ros2_ws 目录运行 python3 src/flylab_diagnostics/test/collision_smoke.py 可用本机模拟 RPC 服务测试，不连接真实 UE。

