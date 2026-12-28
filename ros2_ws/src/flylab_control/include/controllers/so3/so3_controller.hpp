// Copyright 2026 flylab
#pragma once

#include <optional>
#include <flylab_control/controllers/so3/so3_types.hpp>

namespace flylab_control
{
/// 位置外环: PD + 加速度前馈, 几何法构造期望姿态; 姿态内环仍由飞控承担。
class So3Controller
{
public:
  /// 配置非法时抛 std::invalid_argument
  explicit So3Controller(const So3Config & config);

  /// 输入非法或所需垂直推力非正时返回 nullopt (不输出指令)
  [[nodiscard]] std::optional<So3Output> compute(
    const So3State & state, const So3Reference & reference) const;

private:
  So3Config config_;
};
}  // namespace flylab_control
