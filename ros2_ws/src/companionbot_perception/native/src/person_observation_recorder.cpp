#include <companionbot_interfaces/msg/person_observation_array.hpp>
#include "companionbot_perception/host_clock.hpp"
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>

namespace msg=companionbot_interfaces::msg;
class Recorder : public rclcpp::Node {
 public:
  Recorder():Node("person_observation_recorder") {
    clock_id_=companionbot::perception::host_clock_id();
    const auto path=declare_parameter<std::string>("output_file","");
    if(!path.empty()) {file_.open(path,std::ios::out|std::ios::app);
      if(!file_)throw std::runtime_error("cannot open output_file");
      file_<<std::setprecision(17);}
    markers_=create_publisher<visualization_msgs::msg::MarkerArray>("rgbd/person_markers",10);
    sub_=create_subscription<msg::PersonObservationArray>("rgbd/persons",10,
      [this](msg::PersonObservationArray::ConstSharedPtr m){consume(*m);});
  }
 private:
  void number(double x){if(std::isfinite(x))file_<<x;else file_<<"null";}
  void consume(const msg::PersonObservationArray& m) {
    const double arrival=companionbot::perception::host_monotonic_seconds();
    const bool comparable=!clock_id_.empty() && m.source.received_clock_id==clock_id_ &&
      m.source.received_clock_domain=="host_perf_counter";
    const double host_age=comparable?arrival-m.source.received_at_s:std::numeric_limits<double>::quiet_NaN();
    const double ros_age=now().seconds()-m.header.stamp.sec-m.header.stamp.nanosec*1e-9;
    std::string consumer_reason;
    if(!m.available) consumer_reason=m.reason;
    else if(m.contract_version!=1) consumer_reason="unsupported_contract";
    else if(get_publishers_info_by_topic("rgbd/persons").size()>1) consumer_reason="multiple_observation_publishers";
    else if(m.source.clock_domain=="mujoco_sim" &&
      (!comparable || !get_parameter("use_sim_time").as_bool())) consumer_reason="consumer_clock_unavailable";
    else if(!std::isfinite(ros_age) || ros_age>0.2 || ros_age< -0.02) consumer_reason="consumer_source_stale";
    else if(comparable && (!std::isfinite(host_age) || host_age>0.2 || host_age< -0.02)) consumer_reason="consumer_host_stale";
    const bool consumer_valid=consumer_reason.empty();
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;clear.action=visualization_msgs::msg::Marker::DELETEALL;markers.markers.push_back(clear);
    for(const auto& p:m.observations) if(consumer_valid&&p.position_valid) {
      visualization_msgs::msg::Marker marker;marker.header=m.header;marker.ns="shadow_person_observations";
      marker.id=static_cast<int32_t>(p.track_id&0x7fffffff);marker.type=visualization_msgs::msg::Marker::SPHERE;
      marker.action=visualization_msgs::msg::Marker::ADD;marker.pose.position=p.position;marker.pose.orientation.w=1;
      marker.scale.x=marker.scale.y=marker.scale.z=0.15;marker.color.g=0.8;marker.color.b=1;marker.color.a=0.8;
      marker.lifetime=rclcpp::Duration::from_seconds(0.3);markers.markers.push_back(marker);
    }
    markers_->publish(markers);
    if(!file_)return;
    file_<<"{\"contract_version\":"<<m.contract_version<<",\"source_id\":"<<std::quoted(m.source.source_id)
      <<",\"source_epoch\":"<<std::quoted(m.source.source_epoch)<<",\"sequence\":"<<m.source.sequence
      <<",\"source_time_s\":";number(m.source.source_time_s);
    file_<<",\"clock_domain\":"<<std::quoted(m.source.clock_domain)<<",\"clock_id\":"<<std::quoted(m.source.clock_id)
      <<",\"received_clock_id\":"<<std::quoted(m.source.received_clock_id)<<",\"received_clock_domain\":"<<std::quoted(m.source.received_clock_domain)
      <<",\"acquisition_host_s\":";number(m.source.received_at_s);
    file_<<",\"produced_host_s\":";number(m.source.produced_at_s);
    file_<<",\"arrival_host_s\":";number(arrival);
    file_<<",\"arrival_clock_domain\":\"host_perf_counter\",\"arrival_clock_id\":"<<std::quoted(clock_id_);
    file_<<",\"host_age_available\":"<<(comparable?"true":"false");
    file_<<",\"consumer_host_age_s\":";number(host_age);
    file_<<",\"consumer_source_age_s\":";number(ros_age);
    file_<<",\"consumer_valid\":"<<(consumer_valid?"true":"false")
      <<",\"consumer_reason\":"<<std::quoted(consumer_reason);
    file_<<",\"frame_id\":"<<std::quoted(m.header.frame_id)<<",\"stamp_s\":";
    number(m.header.stamp.sec+m.header.stamp.nanosec*1e-9);
    file_<<",\"available\":"<<(m.available?"true":"false")<<",\"reason\":"<<std::quoted(m.reason)
      <<",\"velocity_frame_id\":"<<std::quoted(m.velocity_frame_id)<<",\"source_age_s\":";number(m.source_age_s);
    file_<<",\"synchronization_bound_s\":";number(m.synchronization_bound_s);
    file_<<",\"mapping_uncertainty_s\":";number(m.mapping_uncertainty_s);
    file_<<",\"observations\":[";
    bool first=true;for(const auto& p:m.observations) {
      if(!first)file_<<',';
      first=false;
      file_<<"{\"track_id\":"<<p.track_id<<",\"confidence\":";number(p.confidence);
      file_<<",\"position_valid\":"<<(p.position_valid?"true":"false")<<",\"reason\":"<<std::quoted(p.reason)
        <<",\"anchor\":"<<std::quoted(p.anchor)<<",\"position\":[";
      number(p.position.x);file_<<',';number(p.position.y);file_<<',';number(p.position.z);file_<<"],\"position_covariance\":[";
      for(size_t i=0;i<9;++i){if(i)file_<<',';number(p.position_covariance[i]);}
      file_<<"],\"velocity_valid\":"<<(p.velocity_valid?"true":"false")<<",\"velocity_odom\":[";
      number(p.velocity_odom.x);file_<<',';number(p.velocity_odom.y);file_<<',';number(p.velocity_odom.z);
      file_<<"],\"velocity_covariance_xy\":[";
      for(size_t i=0;i<4;++i){if(i)file_<<',';number(p.velocity_covariance_xy[i]);}
      file_<<"],\"history_samples\":"<<p.history_samples<<",\"depth_m\":";number(p.depth_m);
      file_<<",\"depth_mad_m\":";number(p.depth_mad_m);
      file_<<",\"valid_depth_fraction\":";number(p.valid_depth_fraction);
      file_<<",\"foreground_fraction\":";number(p.foreground_fraction);file_<<'}';
    }
    file_<<"]}\n";file_.flush();
  }
  std::ofstream file_;
  std::string clock_id_;
  rclcpp::Subscription<msg::PersonObservationArray>::SharedPtr sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<Recorder>());}catch(const std::exception& e){
    RCLCPP_ERROR(rclcpp::get_logger("person_observation_recorder"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
