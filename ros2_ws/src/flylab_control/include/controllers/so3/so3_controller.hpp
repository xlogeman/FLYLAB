// Copyright 2026 flylab
#pragma once

#include <optional>
#include <flylab_control/controllers/so3/so3_types.hpp>

namespace flylab_control
{
/// Translational PD outer loop with acceleration feedforward and geometric
/// attitude construction. The flight controller retains the attitude inner loop.
class So3Controller
{
public:
  /// Throws std::invalid_argument for invalid configuration.
  explicit So3Controller(const So3Config & config);

  /// No command for invalid inputs or non-positive required vertical thrust.
  [[nodiscard]] std::optional<So3Output> compute(
    const So3State & state, const So3Reference & reference) const;

private:
  So3Config config_;
};
}  // namespace flylab_control
