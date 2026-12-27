#include "companionbot_social_navigation/surface_model.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace companionbot::social {
namespace {
int64_t stamp(const Observations &m) {return int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;}
template<int N> bool covariance_ok(const Eigen::Matrix<double,N,N> &c) {
  if(!c.allFinite() || !c.isApprox(c.transpose(),1e-9)) return false;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,N,N>> eig(c);
  return eig.info()==Eigen::Success && eig.eigenvalues().minCoeff()>=0;
}
}
void Policy::validate() const {
  for(double v:{ttl_s,neutral_extent_m,front_extent_m,side_extent_m,rear_extent_m,
                max_position_sigma_m,max_surface_speed_m_s})
    if(!std::isfinite(v) || v<=0) throw std::invalid_argument("invalid social policy");
  if(ttl_s>0.2 || amplitude>252 || cutoff<1 || cutoff>=amplitude ||
     front_extent_m<side_extent_m || side_extent_m<rear_extent_m)
    throw std::invalid_argument("social policy violates freshness/cost contract");
}
unsigned char Kernel::cost(double wx,double wy) const {
  const double dx=wx-x,dy=wy-y,cs=std::cos(yaw),sn=std::sin(yaw);
  const double longitudinal=cs*dx+sn*dy,lateral=-sn*dx+cs*dy;
  const double r=std::hypot(dx,dy);
  if(r<=core_m) return static_cast<unsigned char>(amplitude);
  if(r>radius_m) return 0;
  // Gaussian on observed-surface distance outside robot/uncertainty core.
  // Extents denote the cutoff contour, not a reconstructed body radius.
  const double shrink=(r-core_m)/r;
  const double a=longitudinal*shrink/(longitudinal>=0?front_m:rear_m);
  const double b=lateral*shrink/side_m;
  const double value=amplitude*std::exp(std::log(double(cutoff)/amplitude)*(a*a+b*b));
  return value<cutoff?0:static_cast<unsigned char>(std::min(double(amplitude),std::round(value)));
}
Kernel kernel(const Surface &s,const Policy &p,double radius,double age) {
  const Eigen::Matrix2d xy=s.covariance.topLeftCorner<2,2>();
  const double sigma=std::sqrt(Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(xy).eigenvalues().maxCoeff());
  const double core=radius+2*sigma+p.max_surface_speed_m_s*std::max(0.,age);
  const bool directional=p.allow_directional && s.directional;
  const double front=directional?p.front_extent_m:p.neutral_extent_m;
  const double side=directional?p.side_extent_m:p.neutral_extent_m;
  const double rear=directional?p.rear_extent_m:p.neutral_extent_m;
  return {s.position.x(),s.position.y(),directional?std::atan2(s.velocity.y(),s.velocity.x()):0.,
    core,front,side,rear,core+std::max({front,side,rear}),p.amplitude,p.cutoff};
}
void ObservationGate::clear() {
  surfaces_.clear();continuity_.clear();valid_=false;
}
std::string ObservationGate::freshness(int64_t now,double host) const {
  if(!valid_) return "no_valid_observation";
  const auto age=now-stamp(message_);
  const auto ttl=static_cast<int64_t>(std::llround(policy_.ttl_s*1e9));
  if(age< -20000000LL || age>ttl) return "source_stale";
  const double wall=host_age(host);
  if(!std::isfinite(wall) || wall< -0.02 || wall>policy_.ttl_s) return "host_stale";
  return {};
}
std::string ObservationGate::ingest(const Observations &m,int64_t now,double host,const std::string &host_id) {
  surfaces_.clear();valid_=false;
  auto fail=[this](const std::string &reason){continuity_.clear();return reason;};
  const auto &s=m.source;
  if(m.contract_version!=1 || s.contract_version!=2 || !s.has_source_time || !s.has_sequence ||
     s.source_id.empty() || s.source_epoch.empty() || s.clock_id.empty() ||
     s.time_semantics!="rgbd_acquisition" || !std::isfinite(s.source_time_s) ||
     s.source_time_s<0 || s.source_time_s>2147483647. ||
     m.header.stamp.nanosec>=1000000000U) return fail("invalid_source_contract");
  if(m.header.frame_id!="base_footprint" && m.header.frame_id!="odom" && m.header.frame_id!="map")
    return fail("unsupported_position_frame");
  if(s.clock_domain!="mujoco_sim" || std::llround(s.source_time_s*1e9)!=stamp(m))
    return fail("unqualified_clock_mapping");
  if(host_id.empty() || s.received_clock_domain!="host_perf_counter" || s.received_clock_id!=host_id ||
     !std::isfinite(s.received_at_s)) return fail("host_clock_unavailable");
  if(!std::isfinite(m.mapping_uncertainty_s) || m.mapping_uncertainty_s<0 || m.mapping_uncertainty_s>0.002 ||
     !std::isfinite(m.synchronization_bound_s) || m.synchronization_bound_s<0 || m.synchronization_bound_s>0.005)
    return fail("unqualified_sync");
  if(!source_.empty() && s.source_id!=source_) return fail("source_changed");
  if(retired_.count(s.source_epoch)) return fail("retired_epoch_or_capacity");
  if(have_ && s.source_epoch!=epoch_) {
    if(retired_.count(s.source_epoch) || retired_.size()>=32) return fail("retired_epoch_or_capacity");
    retired_.insert(epoch_);epoch_=s.source_epoch;continuity_.clear();latched_=false;have_=false;
  }
  if(have_ && (s.clock_id!=clock_ || s.clock_domain!=clock_domain_)) {
    latched_=true;return fail("same_epoch_clock_changed");
  }
  if(latched_) return fail("sequence_latched");
  // A repeated unavailable notification may refer to the last acquisition.
  // A newer invalid frame still advances the watermark, preventing a delayed
  // older success from resurrecting positions after that invalidation.
  if(have_ && !m.available && s.sequence==sequence_ && stamp(m)==stamp_ns_)
    return fail("producer_unavailable:"+m.reason);
  if(have_ && (s.sequence<=sequence_ || stamp(m)<=stamp_ns_)) {
    latched_=true;return fail("sequence_reversal");
  }
  if(have_ && stamp(m)-stamp_ns_>300000000LL) continuity_.clear();
  source_=s.source_id;epoch_=s.source_epoch;clock_=s.clock_id;clock_domain_=s.clock_domain;
  sequence_=s.sequence;stamp_ns_=stamp(m);have_=true;message_=m;
  if(!m.available) return fail("producer_unavailable:"+m.reason);
  valid_=true;
  if(auto why=freshness(now,host);!why.empty()){valid_=false;return fail(why);}
  std::map<int64_t,unsigned> counts,next;
  for(const auto &p:m.observations) ++counts[p.track_id];
  for(const auto &p:m.observations) {
    if(!p.position_valid || p.anchor!="visible_torso_surface" || counts[p.track_id]!=1 ||
       !std::isfinite(p.confidence) || p.confidence<=0 || p.confidence>1) continue;
    Surface surface;surface.position={p.position.x,p.position.y,p.position.z};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)surface.covariance(i,j)=p.position_covariance[3*i+j];
    if(!surface.position.allFinite() || !covariance_ok<3>(surface.covariance) ||
       Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(surface.covariance).eigenvalues().maxCoeff()>
         policy_.max_position_sigma_m*policy_.max_position_sigma_m) continue;
    next[p.track_id]=std::min(4U,continuity_[p.track_id]+1);
    surface.velocity={p.velocity_odom.x,p.velocity_odom.y,p.velocity_odom.z};
    Eigen::Matrix2d vc;
    vc<<p.velocity_covariance_xy[0],p.velocity_covariance_xy[1],p.velocity_covariance_xy[2],p.velocity_covariance_xy[3];
    if(p.velocity_valid && m.velocity_frame_id=="odom" && p.history_samples>=4 && next[p.track_id]>=4 &&
       surface.velocity.allFinite() && covariance_ok<2>(vc)) {
      const double speed=surface.velocity.head<2>().norm();
      const double sigma=std::sqrt(Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(vc).eigenvalues().maxCoeff());
      surface.directional=speed>3*sigma && speed<=policy_.max_surface_speed_m_s && std::abs(surface.velocity.z())<1e-6;
    }
    surfaces_.push_back(surface);
  }
  continuity_=std::move(next);
  if(!m.observations.empty() && surfaces_.empty()) {valid_=false;return fail("all_positions_rejected");}
  return {};
}
}  // namespace companionbot::social
