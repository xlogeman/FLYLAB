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

加载工作空间后运行 python3 src/flylab_diagnostics/test/smoke.py（工作目录 ros2_ws）。测试使用本机域 97 和独立测试话题，临时目录自动清理。
