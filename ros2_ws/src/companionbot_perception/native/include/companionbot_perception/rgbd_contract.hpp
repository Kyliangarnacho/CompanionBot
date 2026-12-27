#pragma once
#include <companionbot_interfaces/msg/rgbd_frame_metadata.hpp>
#include <cmath>
#include <string>

namespace companionbot::perception {
inline double seconds(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec)+t.nanosec*1e-9;
}
inline bool same_source(const companionbot_interfaces::msg::SourceStamp& a,
                        const companionbot_interfaces::msg::SourceStamp& b) {
  return a.contract_version==2 && b.contract_version==2 && a.has_sequence && b.has_sequence &&
    a.has_source_time && b.has_source_time && !a.source_id.empty() && !a.source_epoch.empty() &&
    !a.clock_id.empty() && !a.clock_domain.empty() && a.source_id==b.source_id &&
    a.source_epoch==b.source_epoch && a.sequence==b.sequence && a.clock_domain==b.clock_domain &&
    a.clock_id==b.clock_id && a.time_semantics==b.time_semantics;
}
inline std::string metadata_error(const companionbot_interfaces::msg::RgbdFrameMetadata& m) {
  if(m.contract_version!=1 || !m.valid || !m.depth_aligned_to_color) return "rgbd_invalid";
  if(!same_source(m.color_source,m.depth_source)) return "rgbd_source_mismatch";
  if(m.color_source.time_semantics!="rgbd_acquisition" ||
     m.header.frame_id.empty() || m.header.frame_id!=m.depth_header.frame_id)
    return "rgbd_frame_semantics";
  if(m.ros_time_mapping_id.empty() || !std::isfinite(m.mapping_uncertainty_s) ||
     m.mapping_uncertainty_s<0 || m.mapping_uncertainty_s>0.002) return "clock_mapping_unavailable";
  if(!std::isfinite(m.synchronization_bound_s) || m.synchronization_bound_s<0 ||
     m.synchronization_bound_s>0.005 || !std::isfinite(m.color_source.source_time_s) ||
     !std::isfinite(m.depth_source.source_time_s) ||
     std::abs(m.color_source.source_time_s-m.depth_source.source_time_s)>m.synchronization_bound_s+1e-9 ||
     std::abs(seconds(m.header.stamp)-seconds(m.depth_header.stamp))>
       m.synchronization_bound_s+2*m.mapping_uncertainty_s+1e-9) return "rgbd_unsynchronized";
  if(m.color_source.clock_domain=="mujoco_sim" &&
     (m.ros_time_mapping_id!="identity:"+m.color_source.clock_id ||
      std::abs(seconds(m.header.stamp)-m.color_source.source_time_s)>1e-9 ||
      std::abs(seconds(m.depth_header.stamp)-m.depth_source.source_time_s)>1e-9))
    return "invalid_sim_time_mapping";
  return {};
}
}  // namespace companionbot::perception
