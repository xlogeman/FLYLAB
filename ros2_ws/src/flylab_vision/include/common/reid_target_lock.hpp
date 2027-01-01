#pragma once
// Compatibility include. New code should include "track/target_selection.hpp" directly.
#include "track/target_selection.hpp"

namespace flylab_vision
{
template<class Detection>
using ReidTargetLock = TargetSelection<Detection>;
}  // namespace flylab_vision
