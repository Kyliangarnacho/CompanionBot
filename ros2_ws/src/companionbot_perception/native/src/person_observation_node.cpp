#include "companionbot_perception/person_geometry.hpp"
#include "companionbot_perception/rgbd_contract.hpp"
#include "companionbot_perception/host_clock.hpp"
#include <companionbot_interfaces/msg/person_detection_array.hpp>
#include <companionbot_interfaces/msg/person_observation_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <chrono>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <fstream>
#include <iomanip>

namespace cp = companionbot::perception;
namespace msg = companionbot_interfaces::msg;
class PersonObservationNode : public rclcpp::Node {
  using Image=sensor_msgs::msg::Image;
  using Info=sensor_msgs::msg::CameraInfo;
  template<class T> using Cache=std::map<int64_t,typename T::ConstSharedPtr>;
  struct Sample {double t,x,y,vx,vy,cxy;};
 public:
  PersonObservationNode():Node("person_observation"), buffer_(get_clock()), listener_(buffer_) {
    host_clock_id_=cp::host_clock_id();
    const auto audit_path=declare_parameter<std::string>("audit_file","");
    if(!audit_path.empty()) {
      audit_.open(audit_path,std::ios::out|std::ios::app);
      if(!audit_)throw std::runtime_error("cannot open audit_file");
      audit_<<std::setprecision(17);
    }
    target_=declare_parameter<std::string>("target_frame","base_footprint");
    max_age_=declare_parameter<double>("max_age_s",0.2);
    if(!std::isfinite(max_age_) || max_age_<=0 || max_age_>0.2)
      throw std::runtime_error("max_age_s must be in (0,0.2]");
    const auto qos=rclcpp::SensorDataQoS().keep_last(8);
    color_sub_=create_subscription<Image>("rgbd/color/image_raw",qos,[this](Image::ConstSharedPtr p){event("color_received",key(p->header.stamp));put(colors_,p);});
    depth_sub_=create_subscription<Image>("rgbd/aligned_depth_to_color/image_raw",qos,[this](Image::ConstSharedPtr p){event("depth_received",key(p->header.stamp));put(depths_,p);});
    info_sub_=create_subscription<Info>("rgbd/color/camera_info",qos,[this](Info::ConstSharedPtr p){event("info_received",key(p->header.stamp));put(infos_,p);});
    meta_sub_=create_subscription<msg::RgbdFrameMetadata>("rgbd/metadata",qos,
      [this](msg::RgbdFrameMetadata::ConstSharedPtr p){
        event("metadata_received",key(p->header.stamp),p->color_source.sequence);
        if(!metadata_epoch_.empty() && metadata_epoch_!=p->color_source.source_epoch) {
          // Images do not carry epochs. Flush cached standard messages on the
          // explicit epoch boundary; the first pair may be unavailable, and
          // must never borrow images retained from the previous acquisition.
          colors_.clear();depths_.clear();infos_.clear();metadata_.clear();histories_.clear();
        }
        metadata_epoch_=p->color_source.source_epoch;put(metadata_,p);
      });
    detections_sub_=create_subscription<msg::PersonDetectionArray>("rgbd/detections",qos,
      [this](msg::PersonDetectionArray::ConstSharedPtr p){
        event("detection_received",key(p->header.stamp),p->source.sequence);
        RCLCPP_DEBUG(get_logger(),"detection %lu at %.6f now %.6f",p->source.sequence,cp::seconds(p->header.stamp),now().seconds());
        if(pending_.size()>=16) {publish_failure(*pending_.front(),"pending_overflow");pending_.pop_front();}
        pending_received_.emplace(key(p->header.stamp),std::chrono::steady_clock::now());
        pending_.push_back(p); last_detection_steady_=std::chrono::steady_clock::now(); timed_out_=false;
        // The complete same-frame cache is normally already present. Process
        // on arrival instead of spending up to another 10ms of acquisition TTL
        // waiting for the retry timer. drain never blocks for missing TF/data.
        drain();
      });
    pub_=create_publisher<msg::PersonObservationArray>("rgbd/persons",10);
    timer_=create_wall_timer(std::chrono::milliseconds(10),[this](){drain();});
  }
 private:
  void event(const std::string& name,int64_t stamp,uint64_t sequence=0,
             double work_s=0,const std::string& reason="") {
    if(!audit_)return;
    audit_<<"{\"event\":"<<std::quoted(name)<<",\"stamp_ns\":"<<stamp
      <<",\"sequence\":"<<sequence<<",\"host_s\":"<<cp::host_monotonic_seconds()
      <<",\"ros_ns\":"<<now().nanoseconds()<<",\"work_s\":"<<work_s
      <<",\"reason\":"<<std::quoted(reason)<<"}\n";
  }
  static int64_t key(const builtin_interfaces::msg::Time& t) {return rclcpp::Time(t).nanoseconds();}
  template<class Ptr> void put(std::map<int64_t,Ptr>& cache,Ptr p) {
    cache[key(p->header.stamp)]=p;
    while(cache.size()>16) cache.erase(cache.begin());
  }
  template<class Ptr> static Ptr find(const std::map<int64_t,Ptr>& cache,int64_t k) {
    const auto i=cache.find(k);return i==cache.end()?nullptr:i->second;
  }
  msg::PersonObservationArray output(const msg::PersonDetectionArray& d) {
    msg::PersonObservationArray out;out.header=d.header;out.header.frame_id=target_;
    out.source=d.source;out.contract_version=1;out.velocity_frame_id="odom";
    out.source_age_s=now().seconds()-cp::seconds(d.header.stamp);return out;
  }
  void publish_failure(const msg::PersonDetectionArray& d,const std::string& why) {
    RCLCPP_DEBUG(get_logger(),"reject %lu: %s",d.source.sequence,why.c_str());
    waiting_tf_.erase(key(d.header.stamp));
    pending_received_.erase(key(d.header.stamp));
    histories_.clear(); auto out=output(d);out.reason=why;pub_->publish(out);last_output_=out;
    event("observation_rejected",key(d.header.stamp),d.source.sequence,0,why);
  }
  std::string owner_error() {
    // A standard Image has no epoch/sequence. Unambiguous topic ownership is
    // therefore also required; near publication timestamps are never pairing proof.
    for(const auto& topic:{"rgbd/color/image_raw","rgbd/aligned_depth_to_color/image_raw",
                          "rgbd/color/camera_info","rgbd/metadata","rgbd/detections"}) {
      if(get_publishers_info_by_topic(topic).size()>1) return "multiple_publishers";
    }
    return {};
  }
  void drain() {
    while(!pending_.empty()) {
      const auto d=pending_.front();const auto k=key(d->header.stamp);
      const double begin=cp::host_monotonic_seconds();
      const double age=now().seconds()-cp::seconds(d->header.stamp);
      const auto received=pending_received_.find(k);
      const bool wait_expired=received==pending_received_.end() ||
        std::chrono::duration<double>(std::chrono::steady_clock::now()-received->second).count()>max_age_;
      std::string why=owner_error();
      auto m=find(metadata_,k);auto color=find(colors_,k);auto info=find(infos_,k);
      Image::ConstSharedPtr depth;
      if(m) depth=find(depths_,key(m->depth_header.stamp));
      if(why.empty() && !m) why="metadata_missing";
      if(why.empty() && !color) why="rgb_missing";
      if(why.empty() && !info) why="camera_info_missing";
      if(why.empty() && !depth) why="depth_missing";
      if(!why.empty()) {
        RCLCPP_DEBUG(get_logger(),"pair wait %lu age %.6f: %s",d->source.sequence,age,why.c_str());
        if(!wait_expired && age<=max_age_ && age>=-0.02 && why!="multiple_publishers") break;
        publish_failure(*d,why);pending_.pop_front();continue;
      }
      why=cp::metadata_error(*m);
      if(why.empty() && (!d->valid || !cp::same_source(d->source,m->color_source) ||
          d->source!=m->color_source)) why="detection_source_mismatch";
      if(why.empty() && d->detections.size()>64) why="too_many_detections";
      if(why.empty() && (d->width!=color->width || d->height!=color->height ||
          color->width!=depth->width || color->height!=depth->height ||
          color->header.frame_id!=m->header.frame_id || depth->header.frame_id!=m->depth_header.frame_id ||
          info->header.frame_id!=m->header.frame_id || d->header.frame_id!=m->header.frame_id ||
          (color->encoding!="rgb8" && color->encoding!="bgr8") || color->step<color->width*3 ||
          color->data.size()<static_cast<size_t>(color->step)*color->height)) why="rgbd_layout_mismatch";
      if(why.empty() && (age>max_age_ || age< -0.02 || !std::isfinite(age)))
        why=waiting_tf_.count(k)?"tf_unavailable":"source_stale";
      if(why.empty()) {
        const auto& source=m->color_source;
        const bool comparable=!host_clock_id_.empty() && source.received_clock_id==host_clock_id_ &&
          source.received_clock_domain=="host_perf_counter";
        if(source.clock_domain=="mujoco_sim" && !comparable) why="host_clock_mapping_unavailable";
        if(comparable) {
          const double host_age=cp::host_monotonic_seconds()-source.received_at_s;
          if(!std::isfinite(host_age)) why="host_clock_mapping_unavailable";
          else if(host_age>max_age_) why=waiting_tf_.count(k)?"tf_unavailable":"host_source_stale";
          else if(host_age< -0.02) why="host_source_future";
        }
      }
      if(why.empty() && !source_id_.empty() && source_id_!=d->source.source_id) why="source_changed";
      if(why.empty() && !epoch_.empty() && epoch_==d->source.source_epoch &&
        (clock_id_!=d->source.clock_id || clock_domain_!=d->source.clock_domain || mapping_id_!=m->ros_time_mapping_id))
        why="source_clock_changed";
      if(why.empty() && !epoch_.empty() && epoch_!=d->source.source_epoch) {
        // Explicit epoch starts a new short-term association; no identity survives it.
        histories_.clear();have_sequence_=false;sequence_reset_latched_=false;
        if(retired_epochs_.size()>=16) why="epoch_history_full_restart_required";
        else retired_epochs_.insert(epoch_);
      }
      if(why.empty() && retired_epochs_.count(d->source.source_epoch)) why="retired_source_epoch";
      if(why.empty() && have_sequence_ && (d->source.sequence<=sequence_ || k<=last_stamp_))
        sequence_reset_latched_=true;
      if(why.empty() && sequence_reset_latched_) why="sequence_or_time_reset";
      if(!why.empty()){publish_failure(*d,why);pending_.pop_front();continue;}
      geometry_msgs::msg::TransformStamped to_target,to_odom;
      try {
        const rclcpp::Time t(d->header.stamp,get_clock()->get_clock_type());
        to_target=buffer_.lookupTransform(target_,d->header.frame_id,t);
        to_odom=buffer_.lookupTransform("odom",target_,t);
      } catch(const tf2::TransformException& error) {
        event("tf_wait",k,d->source.sequence,cp::host_monotonic_seconds()-begin,error.what());
        RCLCPP_DEBUG(get_logger(),"TF wait %lu: %s",d->source.sequence,error.what());
        waiting_tf_.insert(k);
        if(!wait_expired && age<=max_age_) break;
        publish_failure(*d,"tf_unavailable");pending_.pop_front();continue;
      }
      waiting_tf_.erase(k);
      event("tf_ready",k,d->source.sequence,cp::host_monotonic_seconds()-begin);
      pending_received_.erase(k);
      if(wait_expired){publish_failure(*d,"processing_timeout");pending_.pop_front();continue;}
      source_id_=d->source.source_id;epoch_=d->source.source_epoch;sequence_=d->source.sequence;
      clock_id_=d->source.clock_id;clock_domain_=d->source.clock_domain;mapping_id_=m->ros_time_mapping_id;
      last_stamp_=k;have_sequence_=true;
      auto out=output(*d);out.available=true;out.reason="ok";
      out.synchronization_bound_s=m->synchronization_bound_s;
      out.mapping_uncertainty_s=m->mapping_uncertainty_s;
      tf2::Transform transform,odom;tf2::fromMsg(to_target.transform,transform);tf2::fromMsg(to_odom.transform,odom);
      const auto rotation=transform.getBasis();
      std::map<int64_t,size_t> counts;for(const auto& b:d->detections)++counts[b.track_id];
      for(const auto& box:d->detections) {
        auto person=cp::associate_depth(box,*depth,*info);
        if(counts[box.track_id]>1){person.position_valid=false;person.reason="duplicate_track_id";}
        for(const auto& other:d->detections) if(&box!=&other && cp::ambiguous_overlap(box,other)) {
          person.position_valid=false;person.reason="overlapping_detections";
        }
        if(person.position_valid) {
          const auto p=transform*tf2::Vector3(person.position.x,person.position.y,person.position.z);
          person.position.x=p.x();person.position.y=p.y();person.position.z=p.z();
          auto covariance=person.position_covariance;
          for(size_t i=0;i<3;++i) for(size_t j=0;j<3;++j) {
            double c=0;for(size_t a=0;a<3;++a) for(size_t b=0;b<3;++b)
              c+=rotation[i][a]*covariance[3*a+b]*rotation[j][b];
            // TF/box association floors are assumptions, not measured calibration.
            person.position_covariance[3*i+j]=c+(i==j?0.0004:0.0);
          }
          const auto world=odom*p;
          auto& history=histories_[person.track_id];
          const double t=cp::seconds(d->header.stamp);
          if(!history.empty() && (t-history.back().t>0.3 ||
            std::hypot(world.x()-history.back().x,world.y()-history.back().y)>
              3.0*(t-history.back().t)+0.10)) history.clear();
          const auto ro=odom.getBasis();double cxx=0,cyy=0,cxy=0;
          for(size_t a=0;a<3;++a)for(size_t b=0;b<3;++b){
            cxx+=ro[0][a]*person.position_covariance[3*a+b]*ro[0][b];
            cyy+=ro[1][a]*person.position_covariance[3*a+b]*ro[1][b];
            cxy+=ro[0][a]*person.position_covariance[3*a+b]*ro[1][b];
          }
          history.push_back({t,world.x(),world.y(),cxx,cyy,cxy});
          while(history.size()>8 || (!history.empty() && t-history.front().t>0.6))history.pop_front();
          person.history_samples=static_cast<uint32_t>(history.size());
          if(history.size()>=4 && t-history.front().t>=0.15) {
            double mt=0,mx=0,my=0;for(const auto& s:history){mt+=s.t;mx+=s.x;my+=s.y;}
            mt/=history.size();mx/=history.size();my/=history.size();
            double tt=0,tx=0,ty=0,varx=0,vary=0,covxy=0;
            for(const auto& s:history){const double dt=s.t-mt;tt+=dt*dt;tx+=dt*(s.x-mx);ty+=dt*(s.y-my);varx+=dt*dt*s.vx;vary+=dt*dt*s.vy;covxy+=dt*dt*s.cxy;}
            const double vx=tx/tt,vy=ty/tt;
            if(std::hypot(vx,vy)<=3.0) {
              person.velocity_valid=true;person.velocity_odom.x=vx;person.velocity_odom.y=vy;person.velocity_odom.z=0;
              person.velocity_covariance_xy={varx/(tt*tt)+0.01,covxy/(tt*tt),covxy/(tt*tt),vary/(tt*tt)+0.01};
            }
          }
        } else {histories_.erase(person.track_id);}
        out.observations.push_back(person);
      }
      const double t=cp::seconds(d->header.stamp);
      for(auto it=histories_.begin();it!=histories_.end();) {
        if(t-it->second.back().t>0.3)it=histories_.erase(it);else ++it;
      }
      const double geometry_done=cp::host_monotonic_seconds();
      pub_->publish(out);last_output_=out;pending_.pop_front();
      event("observation_published",k,d->source.sequence,geometry_done-begin,out.reason);
    }
    if(!timed_out_ && last_output_.has_value() &&
       std::chrono::duration<double>(std::chrono::steady_clock::now()-last_detection_steady_).count()>0.3) {
      auto out=*last_output_;out.available=false;out.reason="source_timeout";out.observations.clear();
      out.source_age_s=now().seconds()-cp::seconds(out.header.stamp);histories_.clear();pub_->publish(out);timed_out_=true;
    }
  }
  std::string target_,source_id_,epoch_,metadata_epoch_,host_clock_id_,clock_id_,clock_domain_,mapping_id_;double max_age_;
  bool have_sequence_=false,timed_out_=false,sequence_reset_latched_=false;uint64_t sequence_=0;int64_t last_stamp_=0;
  std::set<std::string> retired_epochs_;
  std::set<int64_t> waiting_tf_;
  std::map<int64_t,std::chrono::steady_clock::time_point> pending_received_;
  Cache<Image> colors_,depths_;Cache<Info> infos_;Cache<msg::RgbdFrameMetadata> metadata_;
  std::deque<msg::PersonDetectionArray::ConstSharedPtr> pending_;
  std::map<int64_t,std::deque<Sample>> histories_;
  std::optional<msg::PersonObservationArray> last_output_;
  std::ofstream audit_;
  std::chrono::steady_clock::time_point last_detection_steady_=std::chrono::steady_clock::now();
  tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
  rclcpp::Subscription<Image>::SharedPtr color_sub_,depth_sub_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  rclcpp::Subscription<msg::RgbdFrameMetadata>::SharedPtr meta_sub_;
  rclcpp::Subscription<msg::PersonDetectionArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<msg::PersonObservationArray>::SharedPtr pub_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<PersonObservationNode>());}
  catch(const std::exception& e){RCLCPP_ERROR(rclcpp::get_logger("person_observation"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
