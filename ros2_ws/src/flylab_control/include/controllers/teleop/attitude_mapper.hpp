#pragma once
#include <Eigen/Geometry>
#include <optional>

namespace flylab_control
{
// 输出契约同 So3Output: body FLU → world ENU, 油门归一化 [0,1]。
struct AttitudeCommand
{
  Eigen::Quaterniond orientation;
  double thrust;
};

/// 手动遥控摇杆输入, 全轴 [-1, 1]
struct StickInput
{
  double forward, right, up, left_yaw;
};

/// 摇杆→姿态映射 (手动遥控 attitude 模式, 无位置/速度闭环): 摇杆增量直接
/// 映射为期望姿态角, 偏航由本类积分; reset() 在接管时同步当前机头防跳变。
struct AttitudeLimits
{
  double hover, span, tilt_rad, yaw_rate;  // 悬停油门 / 油门行程 / 最大倾斜 / 偏航角速率
  bool valid() const;
};

class AttitudeMapper
{
public:
  explicit AttitudeMapper(AttitudeLimits limits) : limits_(limits) {}
  /// 同步当前 ENU 机头 (rad) 作为积分起点 (接管瞬间不跳头)
  void reset(double yaw_enu) {yaw_ = yaw_enu;}
  /// 摇杆 [-1,1] + dt → 姿态指令; 非法输入 (超限/dt 异常) 返回 nullopt
  std::optional<AttitudeCommand> step(StickInput axes, double dt);

private:
  AttitudeLimits limits_;
  double yaw_ = 0;
};
}  // namespace flylab_control
