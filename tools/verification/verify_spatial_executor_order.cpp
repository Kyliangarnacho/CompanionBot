// Test-only executor-order fault fixture. It instantiates the exact saved
// production reader; no test delay parameter is added to the production node.
#define main companionbot_saved_spatial_main
#include COMPANIONBOT_SPATIAL_NODE_SOURCE
#undef main

#include <condition_variable>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>
#include <sys/syscall.h>

int main(int argc, char ** argv) {
  const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  if (arguments.size() != 3) {return 2;}
  const std::string mode = arguments[1], output = arguments[2];
  if (mode != "advance_clock" && mode != "pause_clock" && mode != "no_stall") {return 2;}
  rclcpp::init(argc, argv);
  auto node = std::make_shared<companionbot::spatial::SpatialStateNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::int64_t observed_odom_ns = 0;
  bool injected = false;
  nlohmann::json events = nlohmann::json::array();
  const auto emit = [&](const std::string & event) {
      const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      const nlohmann::json row{{"event", event}, {"steady_ns", steady},
        {"ros_ns", node->now().nanoseconds()}, {"observed_odom_ns", observed_odom_ns},
        {"tid", static_cast<std::uint64_t>(::syscall(SYS_gettid))}};
      events.push_back(row);
      std::cout << "fixture_event " << row.dump() << std::endl;
    };
  auto observation = node->create_subscription<nav_msgs::msg::Odometry>(
    "odom", rclcpp::SensorDataQoS(), [&](const nav_msgs::msg::Odometry & message) {
      observed_odom_ns = static_cast<std::int64_t>(message.header.stamp.sec) * 1000000000LL +
        message.header.stamp.nanosec;
    });
  auto injection = node->create_wall_timer(std::chrono::milliseconds(5), [&]() {
      if (injected || observed_odom_ns < 200000000 || mode == "no_stall") {return;}
      injected = true;
      emit("stall_enter");
      // Explicit finite test fault: the reader executor is held while its
      // stock dedicated /clock thread can run. This is never runtime fallback.
      std::mutex mutex;
      std::condition_variable condition;
      std::unique_lock<std::mutex> guard(mutex);
      condition.wait_for(guard, std::chrono::milliseconds(150), [] {return false;});
      emit("stall_exit");
    });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
  while (rclcpp::ok() && !node->failed() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(std::chrono::milliseconds(10));
  }
  const bool failed = node->failed();
  const std::string error = node->error();
  emit("fixture_exit");
  node->close();
  executor.remove_node(node);
  std::ofstream stream(output);
  stream << nlohmann::json{{"mode", mode}, {"reader_failed", failed}, {"error", error},
    {"events", events}, {"injected", injected}, {"last_observed_odom_ns", observed_odom_ns},
    {"scope", "test-only mechanism; not retrospective attribution of historical failure B"}}.dump(2) << '\n';
  observation.reset();
  injection.reset();
  node.reset();
  rclcpp::shutdown();
  return failed ? 1 : 0;
}
