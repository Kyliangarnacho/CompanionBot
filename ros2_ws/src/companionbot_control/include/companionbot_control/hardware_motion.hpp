#pragma once
#include "companionbot_follow/motion_authority.hpp"
#include "companionbot_follow/lightweight_producer.hpp"
#include <memory>
#include <string>
namespace companionbot::follow {
// Device transport composition of the existing sole authority and producer.
// The independent worker produces 50ms blocks; ROS only transports feedback.
// No estimator, software MCU, physical arm or maintenance command exists here.
class HardwareMotionRuntime {
 public:
  HardwareMotionRuntime(std::shared_ptr<MotionAuthority>, ProducerConfig, bool enabled);
  ~HardwareMotionRuntime();
  void start();
  void close();
  void check_health() const;
  std::string report_json() const;
 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}
