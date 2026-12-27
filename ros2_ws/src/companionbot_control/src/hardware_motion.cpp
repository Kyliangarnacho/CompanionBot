#include "companionbot_control/hardware_motion.hpp"
#include "companionbot_follow/full_reference.hpp"
#include "companionbot/wire.h"
#include <companionbot_interfaces/msg/mcu_frame.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nlohmann/json.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <map>
#include <thread>
#include <time.h>

namespace companionbot::follow {
namespace {
using Frame=companionbot_interfaces::msg::McuFrame;
uint64_t mono() { timespec t{}; if(clock_gettime(CLOCK_MONOTONIC,&t)) throw std::runtime_error("monotonic_clock_failed"); return uint64_t(t.tv_sec)*1000000000ULL+t.tv_nsec; }
const char* state_name(uint32_t state) {
  switch(state) { case CB_NORMAL:return "NORMAL"; case CB_BRAKING:return "BRAKING";
    case CB_LONGITUDINAL_STOP:return "LONGITUDINAL_STOP"; case CB_SAFE_HOLD:return "SAFE_HOLD"; }
  throw std::runtime_error("invalid_mcu_safety_state");
}
}
class HardwareMotionRuntime::Impl {
 public:
  Impl(std::shared_ptr<MotionAuthority> authority,ProducerConfig cfg,bool enabled)
    : authority_(std::move(authority)),producer_(cfg),enabled_(enabled) {
    if(!authority_ || cfg.dt!=.002 || cfg.block_samples!=25 || cfg.full_delta_velocity<=authority_->max_velocity_m_s)
      throw std::invalid_argument("invalid_hardware_producer_contract");
    std::ifstream boot("/proc/sys/kernel/random/boot_id"); std::string id;
    if(!(boot>>id)) throw std::runtime_error("host_boot_identity_unavailable");
    clock_id_="linux-boot:"+id;
  }
  ~Impl() {close();}
  void start() {
    if(started_) throw std::runtime_error("hardware_runtime_already_started");
    context_=std::make_shared<rclcpp::Context>(); context_->init(0,nullptr);
    rclcpp::NodeOptions options; options.context(context_).append_parameter_override("use_sim_time",false);
    node_=std::make_shared<rclcpp::Node>("hardware_motion","/companionbot",options);
    pub_=node_->create_publisher<Frame>("mcu/tx",rclcpp::QoS(8));
    status_sub_=node_->create_subscription<Frame>("mcu/rx",rclcpp::QoS(4).best_effort(),[this](const Frame &f){
      if(f.kind!=CB_MSG_STATUS || f.payload.size()!=CB_STATUS_BYTES || !f.session_id || f.host_clock_id!=clock_id_) return;
      const auto now=mono(); if(f.host_deadline_monotonic_ns>now || now-f.host_deadline_monotonic_ns>100000000ULL) return;
      std::lock_guard<std::mutex> guard(mutex_);
      if(session_ && session_!=f.session_id) {error_="MCU session changed: explicit process restart required"; authority_->stop("mcu_session_changed",now*1e-9,true); return;}
      if(session_ && (f.sequence_id<=status_.sequence_id || f.control_tick<status_.control_tick)) return;
      session_=f.session_id; status_=f; received_=f.host_deadline_monotonic_ns; ++statuses_;
    });
    sensor_sub_=node_->create_subscription<Frame>("mcu/sensors",rclcpp::SensorDataQoS(),[this](const Frame &f){
      if(f.kind!=CB_MSG_SENSOR_STATUS || f.payload.size()!=CB_SENSOR_STATUS_BYTES || f.host_clock_id!=clock_id_) return;
      const auto now=mono(); if(f.host_deadline_monotonic_ns>now || now-f.host_deadline_monotonic_ns>100000000ULL) return;
      std::lock_guard<std::mutex> guard(mutex_);
      if(f.session_id!=session_ || (observed_sensor_tick_ && f.control_tick<=observed_sensor_tick_)) return;
      observed_sensor_tick_=f.control_tick;
      sensor_valid_=cb_get_u32(&f.payload[0])==1 && (cb_get_u32(&f.payload[4])&7u)==7u && cb_get_u32(&f.payload[108])==0;
      if(!f.device_time_mapped) return;
      sensor_=f; sensor_received_=f.host_deadline_monotonic_ns;
    });
    rclcpp::ExecutorOptions exec; exec.context=context_;
    executor_=std::make_shared<rclcpp::executors::SingleThreadedExecutor>(exec); executor_->add_node(node_);
    started_=true; running_=true;
    ingress_=std::thread([this]{try {executor_->spin();} catch(const std::exception &e){fail(e.what());}});
    worker_=std::thread([this]{
      try { while(running_) {cycle();std::this_thread::sleep_for(std::chrono::milliseconds(5));} }
      catch(const std::exception &e){fail(e.what());}
    });
  }
  void fail(const std::string &e) {authority_->stop("hardware_runtime_failed",mono()*1e-9,true); std::lock_guard<std::mutex> guard(mutex_);error_=e;running_=false;}
  void emit(uint8_t kind,uint32_t sequence,const uint8_t* data,size_t size,uint64_t now,uint32_t tick) {
    Frame f; f.kind=kind;f.session_id=session_;f.sequence_id=sequence;f.control_tick=tick+40;
    f.host_clock_id=clock_id_;f.host_deadline_monotonic_ns=now+60000000ULL;
    if(size) f.payload.assign(data,data+size);
    pub_->publish(f);++sent_;
  }
  void cycle() {
    std::lock_guard<std::mutex> guard(mutex_);
    if(!error_.empty()) {running_=false;return;}
    const auto now=mono(); const double receipt=now*1e-9,source=node_->now().seconds();
    const bool fresh=received_ && now>=received_ && now-received_<=100000000ULL;
    const bool sensors=fresh && sensor_valid_ && sensor_.device_time_mapped && std::isfinite(sensor_.device_time_uncertainty_s) &&
      sensor_.device_time_uncertainty_s>=0 && sensor_.device_time_uncertainty_s<=.002 &&
      sensor_.sample_horizon_monotonic_ns<=now && now-sensor_.sample_horizon_monotonic_ns<=100000000ULL && sensor_received_ && now>=sensor_received_ && now-sensor_received_<=100000000ULL &&
      cb_get_u32((&sensor_.payload[0]))==1 && (cb_get_u32((&sensor_.payload[0])+4)&7u)==7u &&
      cb_get_u32((&sensor_.payload[0])+108)==0;
    if(!fresh || !sensors || !enabled_) {
      unavailable_=!enabled_?"motion_disabled_by_profile":!fresh?"MCU_status_unavailable_or_stale":"IMU_encoder_driver_unavailable_or_stale";
      last_inhibit_=unavailable_;
      authority_->update_mcu_status_with_provenance("UNAVAILABLE",unavailable_,false,receipt);
      authority_->stop(unavailable_,receipt);
      stopped_=true;return;
    }
    const auto *p=(&status_.payload[0]); const uint32_t state=cb_get_u32(p+4),reason=cb_get_u32(p+8),faults=cb_get_u32(p+12),flags=cb_get_u32(p+28);
    if((faults&~32u)!=0 || !(flags&4u)) {
      unavailable_="MCU_fault_or_estimator_unavailable";
      last_inhibit_=unavailable_;
      authority_->update_mcu_status_with_provenance("UNAVAILABLE",unavailable_,false,receipt);authority_->stop(unavailable_,receipt);stopped_=true;return;
    }
    unavailable_.clear();
    authority_->update_mcu_status_with_provenance((flags&2u)?state_name(state):"DISARMED",owned_reasons_.count(reason)?owned_reasons_.at(reason):std::to_string(reason),owned_reasons_.count(reason)!=0,receipt);
    // Coherent sensor control tick is paired with its probe-mapped horizon.
    // Round up the uncertainty interval; arrival is only a freshness gate.
    const uint32_t tick=sensor_.control_tick+uint32_t(std::ceil((now-sensor_.sample_horizon_monotonic_ns)*.0000005+sensor_.device_time_uncertainty_s/.002));
    auto intent=authority_->sample(source,receipt);
    if(const auto stop=authority_->take_stop(); stop && initialized_) {
      stopped_=true; next_tick_=0;
      if(owned_reasons_.size()>=256) throw std::runtime_error("hardware_stop_reason_capacity");
      const uint16_t code=uint16_t(1024+owned_reasons_.size());owned_reasons_.emplace(code,stop->second);
      uint8_t bytes[3]={CB_HARD,0,0};cb_put_u16(bytes+1,code);emit(CB_MSG_SAFETY,++safety_seq_,bytes,3,now,tick);
      stop_authority_=authority_->execution_state().authority_epoch;
      return;
    }
    const auto owner=authority_->execution_state();
    if(!initialized_ && state==CB_NORMAL) {
      const double position=cb_get_f32(p+32),velocity=cb_get_f32(p+36);
      if(!std::isfinite(position)||!std::isfinite(velocity)||std::abs(velocity)>.03) return;
      producer_.reset(position,0.,cb_get_u32(p)); initialized_=true; stopped_=false;next_tick_=tick+40;
    }
    if(now-last_heartbeat_>=50000000ULL) {
      emit(CB_MSG_HEARTBEAT,++heartbeat_seq_,nullptr,0,now,tick);
      const double yaw=owner.authorized?intent.yaw_rate_target_rad_s:0.;
      uint8_t bytes[8];uint64_t value;std::memcpy(&value,&yaw,8);
      cb_put_u32(bytes,uint32_t(value));cb_put_u32(bytes+4,uint32_t(value>>32));
      emit(CB_MSG_YAW,++yaw_seq_,bytes,8,now,tick);last_heartbeat_=now;
    }
    if(stopped_) {
      // A fresh explicit task lease may recover only a stop created here. It
      // cannot recover boot, independent MCU fault, starvation or heartbeat loss.
      if(!initialized_ || !owner.authorized || owner.authority_epoch<=stop_authority_ || state!=CB_SAFE_HOLD ||
        !owned_reasons_.count(reason) || std::abs(intent.linear_velocity_target_m_s)+std::abs(intent.yaw_rate_target_rad_s)<=1e-9) return;
      uint8_t bytes[5]{};cb_put_u32(bytes,cb_get_u32(p));bytes[4]=CB_HARD;
      emit(CB_MSG_RESUME,++resume_seq_,bytes,5,now,tick);
      producer_.reset(cb_get_f32(p+32),0.,cb_get_u32(p));next_tick_=tick+40;stopped_=false;
    }
    if(state!=CB_NORMAL && (!owned_reasons_.count(reason) || state!=CB_SAFE_HOLD)) {stopped_=true;return;}
    if(next_tick_ && (blocks_==0 || tick+20>=next_tick_)) {
      if(tick+8>=next_tick_) {authority_->stop("hardware_reference_deadline_missed",receipt,true);return;}
      const auto block=producer_.produce(next_tick_,tick*.002,tick*.002-std::max(0.,source-intent.source_time_s),
          owner.authorized?intent.linear_velocity_target_m_s:0.,owner.authorized?intent.yaw_rate_target_rad_s:0.);
      emit(CB_MSG_REFERENCE,block.sequence,block.bytes.data(),block.bytes.size(),now,tick);++blocks_;next_tick_+=25;
    }
  }
  void check_health() const {std::lock_guard<std::mutex> guard(mutex_);if(!error_.empty()) throw std::runtime_error(error_);}
  void close() {
    if(!started_ || closed_) return;
    authority_->stop("hardware_runtime_shutdown",mono()*1e-9,true);
    // Give the sole producer one bounded opportunity to deliver its STOP.
    std::this_thread::sleep_for(std::chrono::milliseconds(15));running_=false;
    if(worker_.joinable()) worker_.join();
    executor_->cancel();
    if(ingress_.joinable()) ingress_.join();
    executor_->remove_node(node_);status_sub_.reset();sensor_sub_.reset();pub_.reset();node_.reset();executor_.reset();
    if(context_->is_valid()) context_->shutdown("hardware_runtime_shutdown");
    closed_=true;
  }
  std::string report() const {
    std::lock_guard<std::mutex> guard(mutex_);
    return nlohmann::json{{"owner","cpp_two_path_producer_shared_motion_authority"},{"motion_enabled",enabled_},
      {"physical_output_authority","MCU_local_physical_arm"},{"hardware_execution_ready",false},{"session",session_},
      {"last_observed_mcu_safety_state_code",statuses_?nlohmann::json(cb_get_u32((&status_.payload[0])+4)):nlohmann::json(nullptr)},
      {"last_observed_mcu_status_flags",statuses_?nlohmann::json(cb_get_u32((&status_.payload[0])+28)):nlohmann::json(nullptr)},
      {"last_observed_mcu_status_receipt_monotonic_ns",received_},
      {"physical_disarm_confirmed",false},
      {"status_messages",statuses_},{"frames_sent",sent_},{"reference_blocks",blocks_},{"stopped",stopped_},
      {"unavailable",unavailable_},{"last_inhibit",last_inhibit_},{"error",error_},{"closed",closed_}}.dump();
  }
 private:
  std::shared_ptr<MotionAuthority> authority_;TwoPathProducer producer_;bool enabled_;
  std::shared_ptr<rclcpp::Context> context_;rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;rclcpp::Publisher<Frame>::SharedPtr pub_;
  rclcpp::Subscription<Frame>::SharedPtr status_sub_,sensor_sub_;std::thread ingress_,worker_;
  mutable std::mutex mutex_;std::atomic<bool> running_{false}; bool started_{},closed_{},initialized_{},stopped_{};
  Frame status_,sensor_;bool sensor_valid_{};uint32_t observed_sensor_tick_{};
  uint32_t session_{},next_tick_{},heartbeat_seq_{},yaw_seq_{},safety_seq_{},resume_seq_{};
  uint64_t received_{},sensor_received_{},last_heartbeat_{},statuses_{},sent_{},blocks_{},stop_authority_{};
  std::string clock_id_,error_,last_inhibit_,unavailable_="awaiting_MCU";std::map<uint32_t,std::string> owned_reasons_;
};
HardwareMotionRuntime::HardwareMotionRuntime(std::shared_ptr<MotionAuthority> a,ProducerConfig p,bool e):impl_(std::make_unique<Impl>(std::move(a),p,e)){}
HardwareMotionRuntime::~HardwareMotionRuntime()=default;
void HardwareMotionRuntime::start(){impl_->start();}
void HardwareMotionRuntime::close(){impl_->close();}
void HardwareMotionRuntime::check_health()const{impl_->check_health();}
std::string HardwareMotionRuntime::report_json()const{return impl_->report();}
}
