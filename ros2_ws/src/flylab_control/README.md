# flylab_control

## 基础 SO(3) 外环

数值组件位于 `include/controllers/so3/` 和 `src/controllers/so3/`。使用
`<flylab_control/controllers/so3/so3_controller.hpp>`，可单独链接
`flylab_control::flylab_control_math`。原有 `flylab_control::flylab_control`
也传递此依赖。数学代码只依赖 Eigen 和 C++17。

控制器不订阅话题、不发指令，也不改变现有节点的控制模式。姿态内环仍由 PX4 负责。
本版本不含扰动观测器、积分项或机型参数表。

### 输入和输出

- `So3State` 与 `So3Reference` 在同一 ENU 坐标系下使用米和秒。
  加速度前馈不含重力。航向参考为弧度，东向为零，逆时针为正。
- `So3Config` 中的逐轴 kp 和 kv 是质量归一化增益，单位为 s⁻² 和 s⁻¹。
  对照 YOPO-Tracker 的基础控制器时，使用 kp = kx / mass、kv = kv_original / mass，
  不可直接照搬力增益。默认增益为零。悬停推力和最大倾角必须显式设置，非法配置抛出
  `std::invalid_argument`。测试常量仅用于数值校验。
- `compute()` 返回可选的 `So3Output`。姿态将 FLU 机体系旋到 ENU 世界系。
  读取四元数时使用 w、x、y、z 访问器，Eigen 的 coeffs() 排列顺序不同。
  推力采用基于悬停值的线性近似，范围为 [0, 1]，单位不是牛顿。
- 倾角超限时等比例缩放三个轴的加速度需求，保留重力补偿，随后限制总推力。
  两种限制分别通过 `tilt_limited` 和 `thrust_limited` 报告。
- 输入非有限、所需竖直比力接近零或为负、姿态构造退化时返回空值。
  空值不可当作悬停指令。状态时效、接管、失效处理和安全约束由调用方负责。
  现有速度 CBF 装饰器不接受姿态推力指令。

### 验证范围

`test_so3_controller` 验证外环计算，`test_attitude_thrust` 使用隔离的 ROS 话题
验证执行层消息。两者均不验证实际机型的推力曲线和 PX4 闭环稳定性。

## 手动遥控的姿态模式（方案 A，SITL）

地面站启动 MAVROS 时无需配置 thrust_scaling——flylab_control 的 MAVROS
客户端启动后会自动向 setpoint_raw 插件节点运行时设置 thrust_scaling=1.0
（插件子节点 use_global_arguments(false)，命令行/params-file 均传不进去，
只能运行时设参；设置完成前 teleop 的姿态控制按钮会被门控拒绝）。
外部启动时请核实 setpoint_raw 插件实际参数。起飞稳定后进入手动遥控，关闭安全模式，双杆回中，
速度模长低于 0.5 m/s、倾角不超过 5° 时从「速度控制」下拉菜单选择「姿态控制」。橙色表示遥控节点
已下发姿态指令，不代表 PX4 已执行。从菜单选择「速度控制」恢复制动，回中后重新给杆。

右杆向前压机头、向右右倾，合成倾角上限 tilt_deg 默认 15°。左杆水平控制
航向积分，竖直控制归一化总推力 hover_thrust ± thrust_span，默认 0.5 ± 0.15。
在 flylab_gcs/config/commands.py 的 TELEOP_CMD 中按仿真机型标定。
回中仅恢复水平、保持目标航向和中位推力，不刹车、不定高、无倾角推力补偿。
速度 CBF 与限速不作用于姿态模式。遥控输入应周期发送，400 ms 无输入即制动，
500 ms 无姿态更新也退出姿态控制。模式回报话题为 /flylab/teleop_mode。

AttitudeMapper 与 So3Controller 都输出 FLU→ENU 的 orientation 和归一化
thrust。方案 B 可将 So3Output 的这两个字段传给 TeleopNode::sendTarget，
复用双链路下发和 CBF 互斥。参考轨迹、状态有效性和接管初始化仍需单独实现。
