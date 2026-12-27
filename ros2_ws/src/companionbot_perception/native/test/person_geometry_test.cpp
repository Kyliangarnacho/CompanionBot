#include "companionbot_perception/person_geometry.hpp"
#include "companionbot_perception/rgbd_contract.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>

namespace cp=companionbot::perception;
namespace msg=companionbot_interfaces::msg;
int main() {
  sensor_msgs::msg::CameraInfo info;info.width=100;info.height=100;
  info.header.frame_id="camera_optical_frame";info.distortion_model="plumb_bob";
  info.k={100,0,50,0,100,50,0,0,1};info.p={100,0,50,0,0,100,50,0,0,0,1,0};
  info.r={1,0,0,0,1,0,0,0,1};info.d={0,0,0,0,0};
  sensor_msgs::msg::Image depth;depth.header=info.header;depth.width=100;depth.height=100;
  depth.encoding="32FC1";depth.step=400;depth.data.resize(40000);
  auto fill=[&](float z){for(size_t i=0;i<10000;++i)std::memcpy(depth.data.data()+i*4,&z,4);};fill(2.0F);
  msg::PersonDetection box;box.track_id=1;box.confidence=0.9;box.x_min=25;box.x_max=75;box.y_min=10;box.y_max=90;
  auto p=cp::associate_depth(box,depth,info);assert(p.position_valid);assert(!p.velocity_valid);
  assert(p.depth_m==2 && std::abs(p.position.x)<1e-12 && std::abs(p.position.y+0.12)<1e-12);
  assert(p.position_covariance[0]>0 && p.position_covariance[8]>0);
  fill(std::numeric_limits<float>::quiet_NaN());assert(cp::associate_depth(box,depth,info).reason=="insufficient_valid_depth");
  fill(0);assert(!cp::associate_depth(box,depth,info).position_valid);
  fill(std::numeric_limits<float>::infinity());assert(!cp::associate_depth(box,depth,info).position_valid);
  fill(8.1F);assert(!cp::associate_depth(box,depth,info).position_valid);
  fill(0.19F);assert(!cp::associate_depth(box,depth,info).position_valid);
  fill(2);for(int y=0;y<100;++y)for(int x=50;x<100;++x){float z=5;std::memcpy(depth.data.data()+y*400+x*4,&z,4);}
  assert(cp::associate_depth(box,depth,info).reason=="ambiguous_depth_boundary");
  fill(2);auto changed=box;changed.x_min=40;changed.x_max=90;assert(cp::ambiguous_overlap(box,changed));
  changed.x_min=76;changed.x_max=99;assert(!cp::ambiguous_overlap(box,changed));
  changed=box;changed.x_min=-1;assert(!cp::associate_depth(changed,depth,info).position_valid);
  changed=box;changed.track_id=-1;assert(!cp::associate_depth(changed,depth,info).position_valid);
  changed=box;changed.confidence=std::numeric_limits<double>::quiet_NaN();assert(!cp::associate_depth(changed,depth,info).position_valid);
  auto badinfo=info;badinfo.k[0]=0;assert(cp::associate_depth(box,depth,badinfo).reason=="invalid_camera_info");
  badinfo=info;badinfo.p[0]=0;assert(!cp::associate_depth(box,depth,badinfo).position_valid);
  badinfo=info;badinfo.header.frame_id="other";assert(!cp::associate_depth(box,depth,badinfo).position_valid);
  badinfo=info;badinfo.distortion_model="equidistant";assert(!cp::associate_depth(box,depth,badinfo).position_valid);
  depth.is_bigendian=true;assert(cp::associate_depth(box,depth,info).reason=="invalid_depth_layout");depth.is_bigendian=false;
  depth.encoding="16UC1";depth.step=200;depth.data.resize(20000);
  for(size_t i=0;i<10000;++i){uint16_t mm=2000;std::memcpy(depth.data.data()+i*2,&mm,2);}
  assert(cp::associate_depth(box,depth,info).depth_m==2);
  depth.data.resize(100);assert(cp::associate_depth(box,depth,info).reason=="invalid_depth_layout");
  msg::RgbdFrameMetadata m;m.contract_version=1;m.valid=true;m.depth_aligned_to_color=true;
  m.header=info.header;m.depth_header=m.header;m.header.stamp.sec=1;m.depth_header.stamp.sec=1;
  m.color_source.contract_version=2;m.color_source.source_id="mujoco:rgbd";m.color_source.source_epoch="epoch";
  m.color_source.has_sequence=true;m.color_source.has_source_time=true;m.color_source.sequence=10;
  m.color_source.source_time_s=1;m.color_source.clock_domain="mujoco_sim";m.color_source.clock_id="sim:epoch";
  m.color_source.time_semantics="rgbd_acquisition";m.depth_source=m.color_source;
  m.ros_time_mapping_id="identity:sim:epoch";assert(cp::metadata_error(m).empty());
  auto bad=m;bad.depth_source.sequence=11;assert(cp::metadata_error(bad)=="rgbd_source_mismatch");
  bad=m;bad.depth_source.source_epoch="other";assert(!cp::metadata_error(bad).empty());
  bad=m;bad.depth_source.clock_id="other";assert(!cp::metadata_error(bad).empty());
  bad=m;bad.depth_source.source_id="other";assert(!cp::metadata_error(bad).empty());
  bad=m;bad.depth_source.source_time_s+=0.01;assert(cp::metadata_error(bad)=="rgbd_unsynchronized");
  bad=m;bad.synchronization_bound_s=0.006;assert(!cp::metadata_error(bad).empty());
  bad=m;bad.mapping_uncertainty_s=0.003;assert(cp::metadata_error(bad)=="clock_mapping_unavailable");
  bad=m;bad.header.stamp.sec=2;assert(!cp::metadata_error(bad).empty());
  bad=m;bad.ros_time_mapping_id="invented";assert(cp::metadata_error(bad)=="invalid_sim_time_mapping");
  std::cout<<"person_geometry and rgbd provenance cases passed\n";
}
