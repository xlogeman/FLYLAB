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
