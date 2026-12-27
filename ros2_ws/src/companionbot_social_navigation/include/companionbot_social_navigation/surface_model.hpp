#pragma once
#include <companionbot_interfaces/msg/person_observation_array.hpp>
#include <Eigen/Core>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace companionbot::social {
using Observations = companionbot_interfaces::msg::PersonObservationArray;
struct Policy {
  double ttl_s{0.2};
  double neutral_extent_m{0.6}, front_extent_m{0.9}, side_extent_m{0.6}, rear_extent_m{0.45};
  double max_position_sigma_m{0.15}, max_surface_speed_m_s{0.5};
  int amplitude{220}, cutoff{10};
  bool allow_directional{false};
  void validate() const;
};
struct Surface {
  Eigen::Vector3d position;
  Eigen::Matrix3d covariance;
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  bool directional{false};
};
struct Kernel {
  double x, y, yaw, core_m, front_m, side_m, rear_m, radius_m;
  int amplitude, cutoff;
  unsigned char cost(double wx, double wy) const;
};
// Stateless spatial model: never shifts a surface to an assumed human centre.
Kernel kernel(const Surface &, const Policy &, double robot_radius_m, double age_s);
class ObservationGate {
 public:
  explicit ObservationGate(Policy policy = {}):policy_(policy) {policy_.validate();}
  std::string ingest(const Observations &, int64_t ros_now_ns, double host_now_s,
                     const std::string & host_clock_id);
  std::string freshness(int64_t ros_now_ns, double host_now_s) const;
  void clear();
  const std::vector<Surface>& surfaces() const {return surfaces_;}
  const Observations& message() const {return message_;}
  double host_age(double now_s) const {return now_s-message_.source.received_at_s;}
 private:
  Policy policy_;
  Observations message_;
  std::vector<Surface> surfaces_;
  std::map<int64_t, unsigned> continuity_;
  std::string source_, epoch_, clock_, clock_domain_;
  std::set<std::string> retired_;
  uint64_t sequence_{0};
  int64_t stamp_ns_{0};
  bool have_{false}, valid_{false}, latched_{false};
};
}  // namespace companionbot::social
