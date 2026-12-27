#include "companionbot_social_navigation/social_layer.hpp"
#include <companionbot_perception/host_clock.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>

namespace companionbot::social {
namespace {
template<class Gid> std::string gid_string(const Gid &gid) {
  std::ostringstream out;out<<std::hex<<std::setfill('0');
  for(auto b:gid) out<<std::setw(2)<<unsigned(b);
  return out.str();
}
Eigen::Matrix3d rotation(const geometry_msgs::msg::Quaternion &q) {
  tf2::Quaternion quaternion;tf2::fromMsg(q,quaternion);const tf2::Matrix3x3 r(quaternion);
  Eigen::Matrix3d result;for(int i=0;i<3;++i)for(int j=0;j<3;++j)result(i,j)=r[i][j];return result;
}
}
void SocialLayer::Bounds::include(const Kernel &k) {
  if(!valid){x0=k.x-k.radius_m;y0=k.y-k.radius_m;x1=k.x+k.radius_m;y1=k.y+k.radius_m;valid=true;}
  else {x0=std::min(x0,k.x-k.radius_m);y0=std::min(y0,k.y-k.radius_m);
    x1=std::max(x1,k.x+k.radius_m);y1=std::max(y1,k.y+k.radius_m);}
}
void SocialLayer::Bounds::merge(double *a,double *b,double *c,double *d) const {
  if(valid){*a=std::min(*a,x0);*b=std::min(*b,y0);*c=std::max(*c,x1);*d=std::max(*d,y1);}
}
void SocialLayer::onInitialize() {
  auto node=node_.lock();if(!node)throw std::runtime_error("social costmap lifecycle node expired");
  const auto parameter=[this,&node](const std::string &key,auto value){
    declareParameter(key,rclcpp::ParameterValue(value));return node->get_parameter(name_+"."+key);
  };
  enabled_=true;
  topic_=parameter("observation_topic",std::string("/companionbot/rgbd/persons")).as_string();
  shadow_=parameter("shadow",true).as_bool();
  current_=shadow_;
  policy_.ttl_s=parameter("ttl_s",0.2).as_double();
  policy_.neutral_extent_m=parameter("neutral_extent_m",0.6).as_double();
  policy_.front_extent_m=parameter("front_extent_m",0.9).as_double();
  policy_.side_extent_m=parameter("side_extent_m",0.6).as_double();
  policy_.rear_extent_m=parameter("rear_extent_m",0.45).as_double();
  policy_.max_position_sigma_m=parameter("max_position_sigma_m",0.15).as_double();
  policy_.max_surface_speed_m_s=parameter("max_surface_speed_m_s",0.5).as_double();
  policy_.allow_directional=parameter("allow_directional",false).as_bool();
  policy_.amplitude=parameter("amplitude",220).as_int();
  policy_.cutoff=parameter("cutoff",10).as_int();
  policy_.validate();gate_=ObservationGate(policy_);
  host_id_=companionbot::perception::host_clock_id();
  rclcpp::SubscriptionOptions options;options.callback_group=callback_group_;
  subscription_=node->create_subscription<Observations>(topic_,rclcpp::QoS(1).reliable(),
    [this](Observations::ConstSharedPtr message,const rclcpp::MessageInfo &info){
      if(!active_.load()) return;
      std::lock_guard<std::mutex> lock(input_mutex_);
      latest_=std::move(message);latest_gid_=gid_string(info.get_rmw_message_info().publisher_gid.data);++received_;
    },options);
  grid_pub_=node->create_publisher<nav_msgs::msg::OccupancyGrid>(name_+"/surface_costs",1);
  status_pub_=node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(name_+"/status",10);
  parameter_guard_=node->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &parameters){
    rcl_interfaces::msg::SetParametersResult result;result.successful=true;
    for(const auto &p:parameters)if(p.get_name().rfind(name_+".",0)==0){
      result.successful=false;result.reason="social policy is fixed during this lifecycle; reconfigure explicitly";break;
    }
    return result;
  });
  // Costmap plugins are configured before Costmap2DROS starts its update loop.
  // Publishers follow the parent lifecycle through activate/deactivate.
}
void SocialLayer::activate() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  grid_pub_->on_activate();status_pub_->on_activate();active_=true;
}
void SocialLayer::deactivate() {
  active_=false;reset();grid_pub_->on_deactivate();status_pub_->on_deactivate();
}
void SocialLayer::reset() {
  std::lock_guard<std::mutex> state(state_mutex_);
  std::lock_guard<std::mutex> input(input_mutex_);
  latest_.reset();processed_=received_;gate_=ObservationGate(policy_);kernels_.clear();
  // Keep previous world bounds until the next master reset/update clears them.
  reason_="reset";current_=shadow_;
}
std::string SocialLayer::provenance_error() const {
  const auto node=node_.lock();if(!node) return "node_expired";
  const auto publishers=node->get_publishers_info_by_topic(topic_);
  if(publishers.size()!=1) return "observation_publisher_count";
  if(!snapshot_gid_.empty() && gid_string(publishers.front().endpoint_gid())!=snapshot_gid_)
    return "observation_publisher_changed";
  return {};
}
void SocialLayer::updateBounds(double,double,double,double *min_x,double *min_y,double *max_x,double *max_y) {
  const auto started=std::chrono::steady_clock::now();
  struct RecordDuration {
    std::chrono::steady_clock::time_point start;double &result;
    ~RecordDuration(){result=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();}
  } duration{started,bounds_ms_};
  std::lock_guard<std::mutex> state(state_mutex_);
  previous_.merge(min_x,min_y,max_x,max_y);kernels_.clear();
  if(!active_){reason_="inactive";current_=shadow_;previous_={};return;}
  Observations::ConstSharedPtr message;
  {
    std::lock_guard<std::mutex> input(input_mutex_);
    if(received_!=processed_){message=latest_;processed_=received_;snapshot_gid_=latest_gid_;}
  }
  const double host=companionbot::perception::host_monotonic_seconds();
  reason_=provenance_error();
  if(reason_.empty() && message) {
    reason_=gate_.ingest(*message,clock_->now().nanoseconds(),host,host_id_);
    if(!reason_.empty()) ++rejected_;
  }
  if(reason_.empty()) reason_=gate_.freshness(clock_->now().nanoseconds(),host);
  if(!reason_.empty()) gate_.clear();
  if(reason_.empty()) {
    const auto &m=gate_.message();
    try {
      // Exact acquisition-time TF, including physical pitch. No latest fallback.
      const auto transform=tf_->lookupTransform(layered_costmap_->getGlobalFrameID(),m.header.frame_id,
        rclcpp::Time(m.header.stamp),rclcpp::Duration(0,0));
      const auto r=rotation(transform.transform.rotation);
      const auto &t=transform.transform.translation;
      Eigen::Matrix3d vr=Eigen::Matrix3d::Identity();
      if(policy_.allow_directional && std::any_of(gate_.surfaces().begin(),gate_.surfaces().end(),
           [](const Surface &s){return s.directional;})) {
        vr=rotation(tf_->lookupTransform(layered_costmap_->getGlobalFrameID(),"odom",
          rclcpp::Time(m.header.stamp),rclcpp::Duration(0,0)).transform.rotation);
      }
      const double age=std::max(gate_.host_age(host),double(clock_->now().nanoseconds()-rclcpp::Time(m.header.stamp).nanoseconds())*1e-9);
      for(auto surface:gate_.surfaces()) {
        surface.position=r*surface.position+Eigen::Vector3d(t.x,t.y,t.z);
        surface.covariance=r*surface.covariance*r.transpose();surface.velocity=vr*surface.velocity;
        kernels_.push_back(kernel(surface,policy_,layered_costmap_->getCircumscribedRadius(),age));
      }
    } catch(const tf2::TransformException &){reason_="acquisition_tf_unavailable";kernels_.clear();gate_.clear();}
  }
  current_=shadow_ || reason_.empty();
  Bounds next;for(const auto &k:kernels_)next.include(k);
  next.merge(min_x,min_y,max_x,max_y);previous_=next;
}
void SocialLayer::updateCosts(nav2_costmap_2d::Costmap2D &master,int min_i,int min_j,int max_i,int max_j) {
  const auto started=std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> state(state_mutex_);
  const double host=companionbot::perception::host_monotonic_seconds();
  if(reason_.empty()) {
    auto error=provenance_error();
    if(error.empty())error=gate_.freshness(clock_->now().nanoseconds(),host);
    if(!error.empty()){reason_=error;kernels_.clear();gate_.clear();current_=shadow_;}
  }
  nav_msgs::msg::OccupancyGrid grid;
  const bool publish=grid_pub_->get_subscription_count()>0 && grid_pub_->is_activated();
  if(publish) {
    grid.header.frame_id=layered_costmap_->getGlobalFrameID();grid.header.stamp=clock_->now();
    grid.info.width=master.getSizeInCellsX();grid.info.height=master.getSizeInCellsY();
    grid.info.resolution=master.getResolution();grid.info.origin.position.x=master.getOriginX();
    grid.info.origin.position.y=master.getOriginY();grid.info.origin.orientation.w=1;
    grid.data.assign(grid.info.width*grid.info.height,0);
  }
  size_t cells=0;
  for(const auto &k:kernels_) {
    int x0,y0,x1,y1;master.worldToMapEnforceBounds(k.x-k.radius_m,k.y-k.radius_m,x0,y0);
    master.worldToMapEnforceBounds(k.x+k.radius_m,k.y+k.radius_m,x1,y1);
    x0=std::max(x0,min_i);y0=std::max(y0,min_j);x1=std::min(x1+1,max_i);y1=std::min(y1+1,max_j);
    for(int y=y0;y<y1;++y)for(int x=x0;x<x1;++x) {
      double wx,wy;master.mapToWorld(x,y,wx,wy);const auto value=k.cost(wx,wy);if(!value)continue;
      ++cells;
      if(publish){auto &cell=grid.data[y*grid.info.width+x];cell=std::max(cell,static_cast<int8_t>(std::lround(value*100./252)));}
      const auto old=master.getCost(x,y);
      if(!shadow_ && old!=nav2_costmap_2d::NO_INFORMATION)master.setCost(x,y,std::max(old,value));
    }
  }
  if(publish)grid_pub_->publish(grid);
  ++updates_;
  publish_status(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count(),cells);
}
void SocialLayer::publish_status(double elapsed,size_t cells) {
  if(!status_pub_->is_activated())return;
  diagnostic_msgs::msg::DiagnosticArray array;array.header.stamp=clock_->now();
  diagnostic_msgs::msg::DiagnosticStatus status;status.name=name_+"/visible_surface_preferences";
  status.hardware_id="simulation_host_only";status.level=reason_.empty()?0:1;
  status.message=reason_.empty()?(gate_.surfaces().empty()?"fresh_empty":"fresh_surface"):reason_;
  const auto value=[&status](const std::string &key,const std::string &v){diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=v;status.values.push_back(kv);};
  value("mode",shadow_?"SHADOW":"SOCIAL");value("current",current_?"true":"false");
  value("surface_count",std::to_string(kernels_.size()));value("computed_cells",std::to_string(cells));
  value("update_ms",std::to_string(elapsed+bounds_ms_));value("bounds_ms",std::to_string(bounds_ms_));
  value("costs_ms",std::to_string(elapsed));value("rejected_messages",std::to_string(rejected_));
  value("updates",std::to_string(updates_));value("sequence",std::to_string(gate_.message().source.sequence));
  value("host_age_s",std::to_string(gate_.host_age(companionbot::perception::host_monotonic_seconds())));
  value("directional_enabled",policy_.allow_directional?"true":"false");
  array.status.push_back(status);status_pub_->publish(array);
}
}  // namespace companionbot::social
PLUGINLIB_EXPORT_CLASS(companionbot::social::SocialLayer,nav2_costmap_2d::Layer)
