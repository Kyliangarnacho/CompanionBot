#include "companionbot_social_navigation/surface_model.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using namespace companionbot::social;
Observations frame(uint64_t seq=0,const std::string &epoch="e1") {
  Observations m;m.contract_version=1;m.available=true;m.header.frame_id="base_footprint";
  m.source.contract_version=2;m.source.source_id="rgbd";m.source.source_epoch=epoch;
  m.source.has_sequence=true;m.source.sequence=seq;m.source.has_source_time=true;
  m.source.source_time_s=1+seq*.1;m.header.stamp.sec=1+seq/10;m.header.stamp.nanosec=(seq%10)*100000000;
  m.source.time_semantics="rgbd_acquisition";m.source.clock_domain="mujoco_sim";m.source.clock_id="sim1";
  m.source.received_clock_domain="host_perf_counter";m.source.received_clock_id="host1";
  m.source.received_at_s=10+seq*.1;m.velocity_frame_id="odom";
  companionbot_interfaces::msg::PersonObservation p;p.track_id=1;p.position_valid=true;p.confidence=.9;
  p.anchor="visible_torso_surface";p.position.x=2;p.position.z=1;
  p.position_covariance={.0004,0,0,0,.0004,0,0,0,.0004};
  p.velocity_valid=true;p.velocity_odom.x=.3;p.history_samples=4;
  p.velocity_covariance_xy={.0001,0,0,.0001};m.observations.push_back(p);return m;
}
std::string ingest(ObservationGate &g,const Observations &m,double age=.05) {
  return g.ingest(m,int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec+int64_t(std::llround(age*1e9)),
    m.source.received_at_s+age,"host1");
}
int main() {
  Policy p;p.allow_directional=true;ObservationGate gate(p);
  for(uint64_t i=0;i<4;++i){assert(ingest(gate,frame(i)).empty());assert(gate.surfaces()[0].directional==(i==3));}
  const auto s=gate.surfaces()[0];const auto k=kernel(s,p,.174,.1);
  assert(k.x==2 && k.y==0);assert(k.cost(k.x+.8,k.y)>k.cost(k.x-.8,k.y));
  assert(k.cost(k.x,k.y+.8)==k.cost(k.x,k.y-.8));assert(k.cost(k.x+4,k.y)==0);
  auto neutral=s;neutral.directional=false;const auto n=kernel(neutral,p,.174,.1);
  assert(n.cost(n.x+.7,n.y)==n.cost(n.x-.7,n.y));
  assert(n.cost(n.x+.7,n.y)==n.cost(n.x,n.y+.7));
  assert(k.cost(k.x,k.y)<=252);
  // Any missing ID breaks directional continuity, even a single missed frame.
  auto empty=frame(4);empty.observations.clear();assert(ingest(gate,empty).empty());assert(gate.surfaces().empty());
  assert(ingest(gate,frame(5)).empty());assert(!gate.surfaces()[0].directional);
  // Epoch boundaries retire old data; reordered messages cannot resurrect it.
  assert(ingest(gate,frame(0,"e2")).empty());assert(!gate.surfaces()[0].directional);
  assert(ingest(gate,frame(6,"e1"))=="retired_epoch_or_capacity");
  assert(ingest(gate,frame(1,"e2")).empty());
  assert(ingest(gate,frame(1,"e2"))=="sequence_reversal");
  assert(ingest(gate,frame(2,"e2"))=="sequence_latched");
  assert(ingest(gate,frame(0,"e3")).empty());
  assert(gate.freshness(1200000000LL,10.2).empty());
  assert(gate.freshness(1200000001LL,10.2)=="source_stale");
  assert(gate.freshness(1100000000LL,10.200001)=="host_stale");
  // Invalid geometry / unsupported clocks fail rather than becoming zero-speed centres.
  auto bad=frame(1,"e3");bad.observations[0].anchor="body_center";
  assert(ingest(gate,bad)=="all_positions_rejected");assert(gate.surfaces().empty());
  bad=frame(2,"e3");bad.observations[0].position_covariance[0]=-.01;
  assert(ingest(gate,bad)=="all_positions_rejected");
  bad=frame(3,"e3");bad.observations[0].position.x=std::numeric_limits<double>::quiet_NaN();
  assert(ingest(gate,bad)=="all_positions_rejected");
  bad=frame(4,"e3");bad.observations.push_back(bad.observations[0]);
  assert(ingest(gate,bad)=="all_positions_rejected");
  bad=frame(5,"e3");bad.available=false;bad.reason="source_timeout";
  assert(ingest(gate,bad)=="producer_unavailable:source_timeout");
  bad=frame(6,"e3");bad.source.received_clock_id="foreign";
  assert(ingest(gate,bad)=="host_clock_unavailable");
  bad=frame(7,"e3");bad.source.clock_domain="device";
  assert(ingest(gate,bad)=="unqualified_clock_mapping");
  ObservationGate order;
  assert(ingest(order,frame(0)).empty());
  auto unavailable=frame(2);unavailable.available=false;unavailable.reason="depth_missing";
  assert(ingest(order,unavailable)=="producer_unavailable:depth_missing");
  assert(ingest(order,unavailable)=="producer_unavailable:depth_missing");
  assert(ingest(order,frame(1))=="sequence_reversal");
  assert(ingest(order,frame(3))=="sequence_latched");
  assert(ingest(order,frame(0,"reboot")).empty());
  bool threw=false;try{Policy invalid;invalid.ttl_s=.201;invalid.validate();}catch(const std::invalid_argument &){threw=true;}
  assert(threw);std::cout<<"surface geometry, direction quality, missing-ID/epoch, TTL, invalidity passed\n";
}
