#pragma once
#include "companionbot_social_navigation/surface_model.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <atomic>
#include <mutex>

namespace companionbot::social {
class SocialLayer : public nav2_costmap_2d::Layer {
 public:
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return false;}
  void updateBounds(double,double,double,double*,double*,double*,double*) override;
  void updateCosts(nav2_costmap_2d::Costmap2D&,int,int,int,int) override;
 private:
  struct Bounds {
    double x0{0},y0{0},x1{0},y1{0};bool valid{false};
    void include(const Kernel &);
    void merge(double*,double*,double*,double*) const;
  };
  void publish_status(double elapsed_ms, size_t cells);
  std::string provenance_error() const;
  Policy policy_;
  ObservationGate gate_;
  std::string topic_,host_id_,reason_{"not_received"};
  std::string latest_gid_,snapshot_gid_;
  bool shadow_{true};
  std::atomic<bool> active_{false};
  std::mutex input_mutex_,state_mutex_;
  Observations::ConstSharedPtr latest_;
  uint64_t received_{0},processed_{0},updates_{0},rejected_{0};
  std::vector<Kernel> kernels_;
  Bounds previous_;
  double bounds_ms_{0};
  rclcpp::Subscription<Observations>::SharedPtr subscription_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};
}  // namespace companionbot::social
