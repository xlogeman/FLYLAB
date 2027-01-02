# 目标选择回归测试

在 WSL 的 ROS 2 Humble 环境下运行。需要已构建的工作区依赖、Python 的
`onnx` 和 `rclpy`，以及包内的检测、ReID 和 ORTrack 模型。

```bash
cd ~/flylab/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
MAKEFLAGS=-j2 colcon build --packages-select flylab_vision --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ctest --test-dir build/flylab_vision --output-on-failure
```

ROS 测试串行运行，限定本机并使用 ROS 域 103。运行时请确保这个域没有其他飞行或视觉节点。
只跑节点测试可加 `-R '^(selection_|missing_reid_|light_start)'`。

## 检测与分割后处理

`yolo_session` 用两种张量布局分别测试检测和分割。相同类别的重叠框应被抑制，
不同类别的重叠框应保留。检测按类别输出，使用取整框和 OpenCV 的严格置信度阈值。
分割按置信度降序输出，保留浮点框和等于阈值的候选，按原始 anchor 索引读取掩膜系数。
单独运行可用 `ctest --test-dir build/flylab_vision -R '^yolo_session$' --output-on-failure`。

标注测试解析生成的 JSON，检查四角 ROI、填充轮廓、文字位置、颜色和特殊字符转义。
节点测试检查逐帧推理耗时、FPS 和检出数。分割锁定单个实例后，检出数仍为本帧全部实例数。

## ReID 编码与遮挡恢复

`yolo_session` 检查非方形裁块直接缩放后没有补边，并复用图像和张量缓冲区。
`reid_target_lock` 使用仓库中的 ReID 模型验证越界裁剪、退化框拒绝和向量归一化。
交叉场景用固定纹理表示目标，让置信度更高的同类干扰框占据原位置，再让目标在另一侧出现。
测试检查 TRACK → LOST → SEARCH → TRACK、最后一次有效框、恢复后的原始候选索引和下一帧续跟。
该场景把搜索等待设为 2 帧，匹配与恢复阈值设为 0.995，验证状态转换，不用于评估真实视频准确率。

## 框选与追踪面板

`target_lock` 中的 `request_test` 检查 `SelectionRequest` 如何处理点选与连续框选、无效输入、
单独开始请求和清除请求。框选话题的 `reset` 清除待用框，画面点选话题的 `reset`
才会取消当前锁定。`track_panel_test` 使用指定时刻检查 `TrackPanel` 的 33 ms
限频和强制刷新，并校验状态兼容字段、测量缺失时的空值及显示精度。
这些测试不发送飞行控制命令。

## 选择顺序与停止语义

地面站仅发布一次 ROI。旧客户端仍可通过 `track_begin` 重试待用框，已消费的框不会重放。
地面站测试 `test_tracking_panel.py` 检查框选和取消时的发布顺序。

- 同一帧前收到点选、有效框选或取消时，追踪节点按回调接收顺序保留最后一次选择。
  跨话题不保证与鼠标操作顺序完全一致。无效消息不覆盖有效请求。
- `/flylab/track_roi` 的 `reset` 只清除框和对应的开始请求，保留点选、取消和当前锁定。
- `/flylab/vision_select` 的 `reset` 解除锁定并清除待用框，算法继续处理画面。
- 算法停止指令清空队列、未消费的选择和画面标注。推理线程在处理下一轮图像前
  重置会话。停止后新收到的选择仍可用于下次启动，以兼容启动前框选。
- `display_stop` 阻塞首帧推理，清屏并重启后才释放首帧，检查旧标注不会重新上屏。
  `selection_ros.py` 验证三个节点重启后的空闲状态及检测框、分割轮廓和文字的 RGB 颜色。

## 节点行为基线

`selection_ros.py` 在临时目录生成输出固定目标的 ONNX 模型，逐帧驱动真实节点。
正常路径使用仓库中的 ReID 模型，缺失路径使用不存在的文件。测试不需要启动 AirSim 或 PX4。

| 场景 | 检测和实例分割 | YOLO 追踪 |
|---|---|---|
| 标准档点选首帧 | TRACK，裁块 1 次 | TRACK，裁块 1 次 |
| 标准 → 稳定 → 增强 | 保持锁定 | 保持锁定 |
| 轻量与 ReID 档互切 | 解除锁定 | 解除锁定 |
| 轻量档取消后再送一帧 | 持续 IDLE，可重新点选 | 持续 IDLE，可重新点选 |
| 标准档缺失 ReID 后点选 | 回退到轻量并保持选中 | 报错并保持 IDLE |
| 重发标准档，未点选 | 保持轻量锁定，请求档位为标准 | 保持 IDLE |
| 恢复模型并重新点选 | 恢复标准档，裁块 1 次 | 标准档锁定，裁块 1 次 |

分割另检查左上越界实例的掩膜有效范围、中心与背景像素和源帧时间戳，并在未锁定帧的面板报告后观察 100 ms，
确认没有收到掩膜。首帧裁块次数、缺失模型策略和取消时的掩膜行为均记录当前实现。
若后续有意修改这些行为，应同步更新对应断言和此表。

`smoke_light_start.py` 使用真实检测模型和空白图像，覆盖无 ReID 时轻量框选启动及切档。
固定输出用例只验证节点交互和状态转换，不衡量检测精度或真实飞行中的追踪效果。
