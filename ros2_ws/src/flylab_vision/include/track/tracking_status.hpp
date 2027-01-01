#pragma once

#include <ostream>
#include <string_view>

namespace flylab_vision
{
// Selection persists across LOST/SEARCH. A pending ROI alone is not a lock.
struct TrackingStatus
{
  bool selected;
  std::string_view phase;
};

inline std::ostream & operator<<(std::ostream & out, const TrackingStatus & status)
{
  return out << "\"sel\":" << (status.selected ? 1 : 0)
             << ",\"track_state\":\"" << status.phase << "\"";
}
}  // namespace flylab_vision
