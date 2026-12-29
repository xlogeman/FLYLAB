# flylab_control

## 基础 SO(3) 外环

数值组件位于 `include/controllers/so3/` 和 `src/controllers/so3/`。使用
`<flylab_control/controllers/so3/so3_controller.hpp>`，可单独链接
`flylab_control::flylab_control_math`。原有 `flylab_control::flylab_control`
也传递此依赖。数学代码只依赖 Eigen 和 C++17。

控制器不订阅话题、不发指令，也不改变现有节点的控制模式。姿态内环仍由 PX4 负责。
数学库不含扰动观测器或积分项。地面站负责为遥控节点加载机型配置。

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

## 遥控机型配置（SITL）

地面站每次启动手动遥控时读取安装目录中的
`share/flylab_control/configs/vehicle_profiles/<PX4 target>.yaml`。
以地面站启动的 PX4 机型为准，外部启动时可从 AirSim 识别。
两者冲突、无法判型、配置缺失或校验失败时只开放速度模式。
切换 AirSim 机型后需重新接管。参数在本次接管期间固定。
地面站显示配置摘要，teleop_node 启动时打印实际收到的参数。

| PX4 机型 | hover_thrust | thrust_span（仅姿态模式） |
|---|---:|---:|
| Iris | 0.5 | 0.15 |
| X050 | 0.15 | 0.03 |
| X100 | 0.15 | 0.03 |
| X300 | 0.275 | 0.10 |

悬停值取自仓库中 PX4 的 MPC_THR_HOVER 默认值或机型脚本，未读取在线 HTE。
推力幅度、倾角、增益和参考运动限制是仿真初值，仍需按机型验证。
新增机型时，在地面站 PX4_MODELS 注册并复制配置，将文件名和
vehicle_profile 改为完整 target。修改源码配置后在 ros2_ws 运行
`colcon build --packages-select flylab_control` 以更新安装副本。
单独启动节点时可用 ROS 参数文件，例如在已加载环境的 ros2_ws 中运行

```bash
ros2 run flylab_vision teleop_node --ros-args --params-file install/flylab_control/share/flylab_control/configs/vehicle_profiles/none_fucker_coax_x100.yaml
```

单独启动不带参数文件时沿用原有 manual 默认值，不自动识别机型。

## 手动遥控的姿态模式（方案 A，SITL）

地面站启动 MAVROS 时无需配置 thrust_scaling——flylab_control 的 MAVROS
客户端启动后会自动向 setpoint_raw 插件节点运行时设置 thrust_scaling=1.0
（插件子节点 use_global_arguments(false)，命令行/params-file 均传不进去，
只能运行时设参；设置完成前 teleop 的姿态控制按钮会被门控拒绝）。
外部启动时请核实 setpoint_raw 插件实际参数。起飞稳定后进入手动遥控，关闭安全模式，双杆回中，
速度模长低于 0.5 m/s、倾角不超过 5° 时从「速度控制」下拉菜单选择「姿态控制」。橙色表示遥控节点
已下发姿态指令，不代表 PX4 已执行。从菜单选择「速度控制」恢复制动，回中后重新给杆。

右杆向前压机头、向右右倾，合成倾角上限 tilt_deg 默认 15°。左杆水平控制
航向积分，竖直控制归一化总推力 hover_thrust ± thrust_span，具体值见上表。
回中仅恢复水平、保持目标航向和中位推力，不刹车、不定高、无倾角推力补偿。
速度 CBF 与限速不作用于姿态模式。遥控输入应周期发送，400 ms 无输入即制动，
500 ms 无姿态更新也退出姿态控制。模式回报话题为 /flylab/teleop_mode。

## SO(3) 遥控（方案 B，SITL）

满足上述进入条件且位置和速度有效时，选择「SO(3) 控制」。蓝色表示遥控节点
正在下发 SO(3) 输出。接管时锁定当前位置和航向。右杆按目标航向控制平移，
左杆控制升降与偏航。SO(3) 与速度模式共用 v_xy、v_z 及地面站限速滑杆。
水平范围 5–15 m/s，升降范围 1–5 m/s，默认 10 和 2 m/s。切换模式保留滑杆值。
滑杆改变目标速度上限，参考速度按机型 so3_accel 限制渐变（默认 1.5 m/s²），
降低限速或回中不会瞬时制动。直接姿态模式不使用滑杆，速度 CBF 仅用于速度模式。

teleop_node 的 ROS 参数 so3_kp_xy、so3_kv_xy、so3_kp_z、so3_kv_z 默认分别为
2、3、4、4，共用 hover_thrust 和 tilt_deg。均为仿真初值。控制器没有积分项，
悬停推力失配可造成稳态高度偏差。位置或速度无效、参考误差超过 3 m 或控制间隔
超过 250 ms 时退出 SO(3) 并请求速度制动。制动效果取决于飞控状态估计。
