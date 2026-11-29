#pragma once
#include "openvr.h"
#include <array>
#include <cstring>

namespace chadfbt {
struct TrackerRoleAssignment {
 const char* key;
 const char* role;
};

// Explicitly requested body outputs only. Serial names are driver slots, while
// these values are SteamVR roles. Elbows and all other drivers remain untouched.
inline constexpr std::array<TrackerRoleAssignment,6> core_tracker_roles{{
 {"/devices/chadfbt/chadfbt_hip", "TrackerRole_Waist"},
 {"/devices/chadfbt/chadfbt_chest", "TrackerRole_Chest"},
 {"/devices/chadfbt/chadfbt_left_foot", "TrackerRole_LeftFoot"},
 {"/devices/chadfbt/chadfbt_right_foot", "TrackerRole_RightFoot"},
 {"/devices/chadfbt/chadfbt_left_knee", "TrackerRole_LeftKnee"},
 {"/devices/chadfbt/chadfbt_right_knee", "TrackerRole_RightKnee"},
}};

inline constexpr std::array<TrackerRoleAssignment,2> elbow_tracker_roles{{
 {"/devices/chadfbt/chadfbt_left_elbow", "TrackerRole_LeftElbow"},
 {"/devices/chadfbt/chadfbt_right_elbow", "TrackerRole_RightElbow"},
}};

inline constexpr std::array<TrackerRoleAssignment,8> all_tracker_roles{{
 {"/devices/chadfbt/chadfbt_hip", "TrackerRole_Waist"},
 {"/devices/chadfbt/chadfbt_chest", "TrackerRole_Chest"},
 {"/devices/chadfbt/chadfbt_left_foot", "TrackerRole_LeftFoot"},
 {"/devices/chadfbt/chadfbt_right_foot", "TrackerRole_RightFoot"},
 {"/devices/chadfbt/chadfbt_left_knee", "TrackerRole_LeftKnee"},
 {"/devices/chadfbt/chadfbt_right_knee", "TrackerRole_RightKnee"},
 {"/devices/chadfbt/chadfbt_left_elbow", "TrackerRole_LeftElbow"},
 {"/devices/chadfbt/chadfbt_right_elbow", "TrackerRole_RightElbow"},
}};

struct TrackerRoleAssignmentResult {
 vr::EVRSettingsError write_error=vr::VRSettingsError_None;
 vr::EVRSettingsError read_error=vr::VRSettingsError_None;
 char read_value[128]{};

 bool verified(const TrackerRoleAssignment& requested) const {
  return write_error==vr::VRSettingsError_None
      && read_error==vr::VRSettingsError_None
      && std::strcmp(read_value,requested.role)==0;
 }
};

// IVRSettings writes are independent: a failure can leave earlier writes in
// place. Attempt and read back every requested role so callers report the
// complete outcome.
template<std::size_t N>
inline std::array<TrackerRoleAssignmentResult,N> assign_tracker_roles(
    vr::IVRSettings& settings,
    const std::array<TrackerRoleAssignment,N>& roles) {
 std::array<TrackerRoleAssignmentResult,N> results{};
 for(std::size_t i=0;i<roles.size();++i){
  const auto& request=roles[i];
  settings.SetString(vr::k_pch_Trackers_Section,request.key,request.role,&results[i].write_error);
 }
 for(std::size_t i=0;i<roles.size();++i){
  auto& result=results[i];
  settings.GetString(vr::k_pch_Trackers_Section,roles[i].key,
      result.read_value,sizeof(result.read_value),&result.read_error);
  result.read_value[sizeof(result.read_value)-1]='\0';
 }
 return results;
}

inline std::array<TrackerRoleAssignmentResult,6> assign_core_tracker_roles(vr::IVRSettings& settings) {
 return assign_tracker_roles(settings,core_tracker_roles);
}

inline std::array<TrackerRoleAssignmentResult,2> assign_elbow_tracker_roles(vr::IVRSettings& settings) {
 return assign_tracker_roles(settings,elbow_tracker_roles);
}

inline std::array<TrackerRoleAssignmentResult,8> assign_all_tracker_roles(vr::IVRSettings& settings) {
 return assign_tracker_roles(settings,all_tracker_roles);
}
} // namespace chadfbt
