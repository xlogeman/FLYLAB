#pragma once

#include <optional>
#include <stdexcept>
#include <string_view>

namespace flylab_vision
{
enum class TrackProfile {Light, Standard, Stabilized, Enhanced};
inline constexpr auto standalone_profile = TrackProfile::Enhanced;

struct ProfileSpec
{
  TrackProfile profile;
  const char * name;
  bool reid;
  bool camera_motion;
};

inline constexpr ProfileSpec profile_specs[] = {
  {TrackProfile::Light, "light", false, false},
  {TrackProfile::Standard, "standard", true, false},
  {TrackProfile::Stabilized, "stabilized", true, true},
  {TrackProfile::Enhanced, "enhanced", true, true},
};

inline constexpr const ProfileSpec & profile_spec(TrackProfile profile)
{
  for (const auto & spec : profile_specs) {
    if (spec.profile == profile) {return spec;}
  }
  throw std::invalid_argument("unknown track profile");
}

inline constexpr const char * profile_name(TrackProfile profile)
{
  return profile_spec(profile).name;
}

inline std::optional<TrackProfile> parse_profile(std::string_view name)
{
  for (const auto & spec : profile_specs) {
    if (name == spec.name) {return spec.profile;}
  }
  return std::nullopt;
}

inline constexpr bool requires_reselection(TrackProfile from, TrackProfile to)
{
  return profile_spec(from).reid != profile_spec(to).reid;
}
}  // namespace flylab_vision
