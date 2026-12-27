// The unique production BalanceState -> odom / joints / physical-body TF owner.
// ROS does not schedule the MCU loop. There is no motion command or GT input.
#include "companionbot_control/spatial_state.hpp"

#include <chrono>
#include <cmath>
#include <exception>
#include <array>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <vector>
#include <sys/syscall.h>
#include <time.h>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <companionbot_interfaces/msg/balance_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <nlohmann/json.hpp>

namespace companionbot::spatial {
namespace {
using Steady = std::chrono::steady_clock;
using Message = companionbot_interfaces::msg::BalanceState;
std::int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now().time_since_epoch()).count();
}
std::int64_t cpu_ns() {
  timespec value{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value);
  return value.tv_sec * 1000000000LL + value.tv_nsec;
}
struct ReaderTrace {
  // Fixed storage: no JSON/formatting/file I/O in the reader or executor path.
  std::int64_t steady{}, cpu{}, end_steady{}, end_cpu{}, ros{}, header{-1}, previous{-1};
  std::int64_t dds_source{}, dds_receive{}, tf_return{}, callback_last_steady{};
  std::uint64_t sequence{}, callback{}, publication{}, reception{};
  std::int64_t tid{};
  double source_s{};
  std::array<unsigned char, RMW_GID_STORAGE_SIZE> gid{};
  std::array<char, 64> epoch{};
  int event{};  // 1 callback accepted, 2 rejected, 3 watchdog, 4/5 executor begin/end
  bool epoch_truncated{};
};
nlohmann::json trace_json(const ReaderTrace & row) {
  std::ostringstream gid;
  for (const auto byte : row.gid) {gid << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned>(byte);}
  return {{"event", row.event}, {"callback_order", row.callback}, {"sequence", row.sequence},
    {"epoch", row.epoch.data()}, {"epoch_truncated", row.epoch_truncated},
    {"header_ns", row.header}, {"header_sec", row.header >= 0 ? row.header/1000000000LL : -1},
    {"header_nanosec", row.header >= 0 ? row.header%1000000000LL : -1}, {"source_s", row.source_s}, {"ros_ns", row.ros},
    {"steady_ns", row.steady}, {"thread_cpu_ns", row.cpu}, {"tid", row.tid},
    {"end_steady_ns", row.end_steady}, {"end_thread_cpu_ns", row.end_cpu},
    {"tf_publish_return_steady_ns", row.tf_return}, {"last_callback_steady_ns", row.callback_last_steady},
    {"old_header_ns", row.previous}, {"dt_ns", row.previous >= 0 ? row.header-row.previous : -1},
    {"publisher_gid", gid.str()}, {"dds_source_ns", row.dds_source}, {"dds_receive_ns", row.dds_receive},
    {"dds_publication_sequence", row.publication}, {"dds_reception_sequence", row.reception}};
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {throw std::invalid_argument("invalid_ros_stamp");}
  return stamp.sec + stamp.nanosec * 1e-9;
}
geometry_msgs::msg::Quaternion quaternion(double roll, double pitch, double yaw) {
  const double sr = std::sin(roll/2), cr = std::cos(roll/2);
  const double sp = std::sin(pitch/2), cp = std::cos(pitch/2);
  const double sy = std::sin(yaw/2), cy = std::cos(yaw/2);
  geometry_msgs::msg::Quaternion result;
  result.x = sr*cp*cy - cr*sp*sy;
  result.y = cr*sp*cy + sr*cp*sy;
  result.z = cr*cp*sy - sr*sp*cy;
  result.w = cr*cp*cy + sr*sp*sy;
  return result;
}
template<typename T> std::string text(const T & value) {
  std::ostringstream stream;
  stream.precision(17);
  stream << value;
  return stream.str();
}
}  // namespace

class SpatialStateNode final : public rclcpp::Node {
 public:
  SpatialStateNode() : Node("spatial_state", "/companionbot") {
    auto geometry_path = parameter<std::string>("geometry_config", "");
    if (geometry_path.empty()) {
      geometry_path = ament_index_cpp::get_package_share_directory("companionbot_description") + "/config/minisegway.yaml";
    }
    geometry_ = load_geometry(geometry_path);
    source_config_ = SourceConfig{geometry_.geometry_id,
      parameter<std::string>("expected_source_id", "mujoco:spatial"),
      parameter<std::string>("expected_clock_domain", "mujoco_sim"),
      parameter<std::string>("expected_device_mapping_id", "")};
    gate_ = std::make_unique<SourceGate>(source_config_);
    if (get_parameter("use_sim_time").as_bool() != gate_->simulated()) {
      throw std::invalid_argument("spatial ROS time must match the configured source clock");
    }
    parameter_callback_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & values) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & value : values) {
        if (value.get_name() == "use_sim_time" && value.as_bool() != gate_->simulated()) {
          result.successful = false;
          result.reason = "source_clock_requires_restart";
        }
      }
      return result;
    });
    odom_ = std::make_unique<PlanarOdometry>(OdometryConfig{
      parameter("velocity_std", .03), parameter("yaw_rate_std", .02),
      parameter("position_rw", .005), parameter("yaw_rw", .002), parameter("max_gap_s", .12)});
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS());
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::SensorDataQoS());
    diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    subscription_ = create_subscription<Message>("state/balance", rclcpp::SensorDataQoS(),
      [this](const Message::ConstSharedPtr message, const rclcpp::MessageInfo & info) {receive(*message, info);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {watchdog();});
    started_ = Steady::now();
    if (const auto * path = std::getenv("COMPANIONBOT_SPATIAL_TRACE_DIR")) {
      trace_directory_ = path;
      if (!trace_directory_.empty()) {full_trace_.reserve(trace_capacity_);}
    }
    diagnostics();
  }

  bool failed() const noexcept {return !error_.empty();}
  const std::string & error() const noexcept {return error_;}
  void close() {
    state_ = failed() ? "ERROR" : "CLOSED";
    RCLCPP_INFO(get_logger(), "spatial_reader_summary %s", nlohmann::json({
      {"callbacks", callbacks_}, {"accepted", count_}, {"rejected", rejected_},
      {"max_accepted_gap_ns", max_accepted_gap_ns_}, {"state", state_}}).dump().c_str());
    if (rclcpp::ok(get_node_base_interface()->get_context())) {diagnostics();}
    if (!trace_directory_.empty()) {
      std::filesystem::create_directories(trace_directory_);
      std::ofstream stream(trace_directory_ + "/reader_" + std::to_string(getpid()) + ".jsonl");
      const auto steady_before = steady_ns();
      timespec monotonic{};
      clock_gettime(CLOCK_MONOTONIC, &monotonic);
      const auto steady_after = steady_ns();
      stream << nlohmann::json({{"schema_version", 1}, {"pid", getpid()},
        {"host_clock_alignment", {{"steady_before_ns", steady_before},
          {"monotonic_ns", monotonic.tv_sec*1000000000LL+monotonic.tv_nsec}, {"steady_after_ns", steady_after}}},
        {"clock_domain", "host_steady_clock"}, {"cpu_clock", "CLOCK_THREAD_CPUTIME_ID"},
        {"total", full_trace_total_}, {"retained", full_trace_.size()},
        {"overwritten", full_trace_total_ - full_trace_.size()},
        {"capacity", trace_capacity_}, {"fault", error_}}).dump() << '\n';
      const auto start = full_trace_total_ > trace_capacity_ ? full_trace_total_ % trace_capacity_ : 0;
      for (std::size_t i = 0; i < full_trace_.size(); ++i) {
        stream << trace_json(full_trace_[(start+i)%full_trace_.size()]).dump() << '\n';
      }
    }
  }
  void executor_trace(bool entering) {
    if (trace_directory_.empty()) {return;}
    auto row = trace_now(entering ? 4 : 5);
    retain(row, false);
  }

 private:
  template<typename T> T parameter(const std::string & name, const T & value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  void receive(const Message & message, const rclcpp::MessageInfo & info) {
    if (failed()) {return;}
    const auto & raw = info.get_rmw_message_info();
    const std::int64_t header_ns = static_cast<std::int64_t>(message.header.stamp.sec) * 1000000000LL + message.header.stamp.nanosec;
    const auto ros_ns = now().nanoseconds();
    auto trace = trace_now(1);
    trace.header = header_ns;
    trace.ros = ros_ns;
    trace.source_s = message.meta.source_time_s;
    trace.callback = ++callbacks_;
    trace.sequence = message.meta.sequence;
    trace.dds_source = raw.source_timestamp;
    trace.dds_receive = raw.received_timestamp;
    trace.publication = raw.publication_sequence_number;
    trace.reception = raw.reception_sequence_number;
    std::copy(std::begin(raw.publisher_gid.data), std::end(raw.publisher_gid.data), trace.gid.begin());
    trace.epoch_truncated = message.meta.source_epoch.size() >= trace.epoch.size();
    std::strncpy(trace.epoch.data(), message.meta.source_epoch.c_str(), trace.epoch.size()-1);
    last_callback_steady_ = trace.steady;
    try {
      const auto & meta = message.meta;
      SpatialSample sample{meta.source_epoch, meta.sequence, stamp_seconds(message.header.stamp),
        message.traveled_distance_m, message.forward_velocity_m_s, message.roll_rad,
        message.pitch_rad, message.yaw_rad, message.roll_rate_rad_s, message.pitch_rate_rad_s,
        message.yaw_rate_rad_s, message.wheel_relative_angle_rad, message.wheel_relative_velocity_rad_s,
        message.imu_sample_time_s, message.imu_available_time_s, message.imu_measurement_age_s,
        message.imu_valid, message.imu_stale, message.encoder_valid, header_ns};
      SourceMetadata source{meta.contract_version, message.spatial_contract_version,
        message.header.frame_id, message.geometry_id, meta.source_id, meta.clock_domain, meta.clock_id,
        meta.time_semantics, message.ros_time_mapping_id, meta.has_sequence, meta.has_source_time,
        meta.source_time_s, message.ros_time_uncertainty_s};
      gate_->validate(source, sample, ros_ns * 1e-9, ros_ns);
      const auto estimate = odom_->update(sample);
      gate_->commit(source, sample);
      if (last_header_ns_) {max_accepted_gap_ns_ = std::max(max_accepted_gap_ns_, header_ns - *last_header_ns_);}
      last_header_ns_ = header_ns;
      last_source_time_ = sample.time_s;
      publish(message, sample, estimate);
      trace.tf_return = steady_ns();
      ++count_;
      state_ = "RUNNING";
    } catch (const std::exception & exception) {
      ++rejected_;
      trace.event = 2;
      trace.end_steady = steady_ns();
      trace.end_cpu = cpu_ns();
      retain(trace);
      dump_trace();
      for (const auto & publisher : get_publishers_info_by_topic(subscription_->get_topic_name())) {
        RCLCPP_ERROR(get_logger(), "spatial_reader_publisher node=%s namespace=%s type=%s", publisher.node_name().c_str(),
          publisher.node_namespace().c_str(), publisher.topic_type().c_str());
      }
      fail(exception.what());
      return;
    }
    trace.end_steady = steady_ns();
    trace.end_cpu = cpu_ns();
    retain(trace);
    if (trace.previous >= 0 && header_ns - trace.previous > 20000000LL) {
      RCLCPP_WARN(get_logger(), "spatial_reader_gap %s", trace_json(trace).dump().c_str());
    }
  }

  void publish(const Message & message, const SpatialSample & sample, const PlanarEstimate & estimate) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = message.header.stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = estimate.x_m;
    odom.pose.pose.position.y = estimate.y_m;
    odom.pose.pose.orientation = quaternion(0., 0., estimate.yaw_rad);
    for (const std::size_t dimension : {2, 3, 4}) {odom.pose.covariance[6*dimension + dimension] = 1e6;}
    const std::array<std::size_t, 3> dimensions{0, 1, 5};
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        odom.pose.covariance[6*dimensions[i] + dimensions[j]] = estimate.covariance[3*i + j];
      }
    }
    odom.twist.twist.linear.x = sample.velocity_m_s;
    odom.twist.twist.angular.z = sample.yaw_rate_rad_s;
    odom.twist.covariance[0] = std::pow(odom_->config().velocity_std, 2);
    odom.twist.covariance[35] = std::pow(odom_->config().yaw_rate_std, 2);
    for (const std::size_t dimension : {1, 2, 3, 4}) {odom.twist.covariance[6*dimension + dimension] = 1e6;}
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped planar, body;
    planar.header = odom.header;
    planar.child_frame_id = "base_footprint";
    planar.transform.translation.x = estimate.x_m;
    planar.transform.translation.y = estimate.y_m;
    planar.transform.rotation = odom.pose.pose.orientation;
    body.header.stamp = message.header.stamp;
    body.header.frame_id = "base_footprint";
    body.child_frame_id = "base_link";
    body.transform.translation.z = geometry_.wheel_radius_m;
    body.transform.rotation = quaternion(sample.roll_rad, sample.pitch_rad, 0.);
    tf_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{planar, body});

    sensor_msgs::msg::JointState joints;
    joints.header = message.header;
    joints.name = {"left_wheel_joint", "right_wheel_joint"};
    joints.position = {sample.wheel_angles_rad[geometry_.ros_left_encoder_index],
      sample.wheel_angles_rad[geometry_.ros_right_encoder_index]};
    joints.velocity = {sample.wheel_velocities_rad_s[geometry_.ros_left_encoder_index],
      sample.wheel_velocities_rad_s[geometry_.ros_right_encoder_index]};
    // No actual effort is provided; leave effort unavailable.
    joint_pub_->publish(joints);
  }

  void fail(const std::string & reason) {
    if (failed()) {return;}
    error_ = reason;
    state_ = "ERROR";
    RCLCPP_ERROR(get_logger(), "spatial output inhibited: %s", reason.c_str());
    diagnostics();
  }
  void watchdog() {
    const auto row = trace_now(3);
    retain(row, false);
    if (!failed()) {
      if (get_publishers_info_by_topic(subscription_->get_topic_name()).size() > 1) {
        fail("multiple_balance_state_publishers");
      }
      if (!last_source_time_) {
        if (std::chrono::duration<double>(Steady::now() - started_).count() > 10.) {fail("spatial_source_startup_timeout");}
      } else if (now().nanoseconds() - *last_header_ns_ > odom_->max_gap_ns()) {
        RCLCPP_ERROR(get_logger(), "spatial_watchdog_timeout %s", trace_json(row).dump().c_str());
        dump_trace();
        fail("spatial_source_timeout_while_clock_advances");
      }
    }
    diagnostics();
  }
  void diagnostics() {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.level = failed() ? diagnostic_msgs::msg::DiagnosticStatus::ERROR : diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.name = get_fully_qualified_name();
    status.hardware_id = "host-process:" + std::to_string(getpid());
    status.message = state_;
    const auto add = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue entry;
      entry.key = key;
      entry.value = value;
      status.values.push_back(entry);
    };
    add("runtime_state", state_);
    add("hardware_execution_ready", "False");
    add("samples", text(count_));
    add("rejected", text(rejected_));
    add("fault", error_);
    add("geometry_id", geometry_.geometry_id);
    add("source", source_config_.expected_source_id);
    add("source_clock", source_config_.expected_clock_domain);
    add("last_source_time_s", last_source_time_ ? text(*last_source_time_) : "None");
    add("odom_model", "planar_support_pitch_corrected_wheel_path");
    add("covariance_basis", "declared_uncalibrated_process_assumptions");
    add("map_localization_available", "False");
    add("runtime_language", "C++17/rclcpp");
    diagnostic_msgs::msg::DiagnosticArray result;
    result.header.stamp = now();
    result.status.push_back(std::move(status));
    diagnostic_pub_->publish(result);
  }

  ReaderTrace trace_now(int event) const {
    ReaderTrace row;
    row.event = event;
    row.steady = steady_ns();
    row.cpu = cpu_ns();
    row.tid = syscall(SYS_gettid);
    row.ros = now().nanoseconds();
    row.previous = last_header_ns_.value_or(-1);
    row.callback_last_steady = last_callback_steady_;
    row.callback = callbacks_;
    return row;
  }
  void retain(const ReaderTrace & row, bool forensic = true) {
    if (forensic) {trace_[trace_total_++ % trace_.size()] = row;}
    if (trace_directory_.empty()) {return;}
    if (full_trace_.size() < trace_capacity_) {full_trace_.push_back(row);}
    else {full_trace_[full_trace_total_ % trace_capacity_] = row;}
    ++full_trace_total_;
  }
  void dump_trace() const {
    const auto size = std::min<std::size_t>(trace_total_, trace_.size());
    const auto start = trace_total_ > trace_.size() ? trace_total_ % trace_.size() : 0;
    for (std::size_t i = 0; i < size; ++i) {
      RCLCPP_ERROR(get_logger(), "spatial_reader_trace %s", trace_json(trace_[(start+i)%trace_.size()]).dump().c_str());
    }
  }
  Geometry geometry_;
  SourceConfig source_config_;
  std::unique_ptr<SourceGate> gate_;
  std::unique_ptr<PlanarOdometry> odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::Subscription<Message>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  Steady::time_point started_;
  std::optional<double> last_source_time_;
  std::optional<std::int64_t> last_header_ns_;
  std::int64_t max_accepted_gap_ns_{};
  std::uint64_t callbacks_{};
  std::array<ReaderTrace, 16> trace_{};
  std::uint64_t trace_total_{}, full_trace_total_{};
  static constexpr std::size_t trace_capacity_ = 65536;
  std::vector<ReaderTrace> full_trace_;
  std::string trace_directory_;
  std::int64_t last_callback_steady_{};
  std::uint64_t count_{}, rejected_{};
  std::string state_{"STARTING"}, error_;
};
}  // namespace companionbot::spatial

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  std::shared_ptr<companionbot::spatial::SpatialStateNode> node;
  try {
    node = std::make_shared<companionbot::spatial::SpatialStateNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !node->failed()) {
      node->executor_trace(true);
      executor.spin_once(std::chrono::milliseconds(100));
      node->executor_trace(false);
    }
    result = node->failed() ? 1 : 0;
    node->close();
    executor.remove_node(node);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(rclcpp::get_logger("spatial_state"), "%s", exception.what());
    result = 1;
  }
  node.reset();
  rclcpp::shutdown();
  return result;
}
