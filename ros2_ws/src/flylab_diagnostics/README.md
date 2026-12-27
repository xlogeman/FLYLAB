# flylab_diagnostics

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
- data/commands.csv 保存 /planning/pos_cmd 的位置、速度、加速度、偏航、偏航率和消息原有轨迹编号。指令是否被 PX4 执行需要其他证据。
- data/sensors.csv 保存 /airsim/lidar/points_raw 与 /cloud_registered 的宽×高及字节数，包含无效点，不保存点内容。
- events.csv 记录会话起止、各话题首次接收和源时间戳倒退。
- summary.csv 记录写入行数和写队列溢出数。CLOSED 表示正常关闭，INCOMPLETE 表示尚未完成。

elapsed_ns 为节点启动后的单调时间，interval_ns 为同一订阅两次回调间隔，首帧为 -1。receive_ros_ns 是回调时 ROS 时间，source_ns 是消息 header.stamp。核实两个时钟的映射前不要相减推断链路延迟。

使用 best effort 订阅，深度 20。后台写队列上限 8192 行，每秒刷新文件流。队列丢弃数不包括 DDS 丢包。进程被强制终止可能丢失尾部数据。

## 时序和负载

每秒记录一个窗口，正常退出时追加最后一个短窗口。elapsed_ns 为窗口结束时刻，window_ns 为实测时长。分析频率和 CPU 峰值时留意过短的尾窗。

- data/timing.csv 每个订阅每窗一行。count 和 hz 表示收到的消息数和接收频率。silence_ms 为距上次回调的时间，从未收到时留空。max_interval_ms 为本窗内结束的最大回调间隔，可跨窗。停发时仍写零频率，持续断流看 silence_ms。
- backwards 统计源时间戳回退次数。missing_stamp 统计源时间或接收 ROS 时间非正的样本，这些样本不计入分位数。offset_p50_ms、offset_p95_ms、offset_p99_ms 是接收 ROS 时间减源时间的有符号差值，按窗取最近秩分位数。低频话题的 P99 常等于最大值。
- 原始雷达时间戳对应扫描开始，bridge_super 输出对应扫描结束。差值可能包含扫描时间、时钟偏移、传输和回调等待。不要用两路分位数相减估算配准耗时。
- data/system.csv 记录 WSL 内 /proc/stat 的 CPU 忙碌百分比（iowait 计入空闲）、记录器进程 CPU 百分比（单核为 100%）、WSL 可用内存、记录器常驻内存（KiB）、采样时待写队列长度及累计溢出行数。不可用的指标留空。Windows 侧 UE 和 GPU 负载不在采集范围内。

加载工作空间后运行 python3 src/flylab_diagnostics/test/smoke.py（工作目录 ros2_ws）。测试使用本机域 97 和独立测试话题，临时目录自动清理。
