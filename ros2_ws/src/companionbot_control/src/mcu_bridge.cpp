#include "companionbot_control/serial_port.hpp"
#include "companionbot_control/device_clock.hpp"
#include "companionbot/wire.h"
#include <companionbot_interfaces/msg/mcu_frame.hpp>
#include <companionbot_interfaces/msg/balance_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <algorithm>
#include <array>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <thread>
#include <cmath>
#include <cstdlib>

namespace companionbot {
using McuFrame=companionbot_interfaces::msg::McuFrame;
using namespace std::chrono_literals;
class McuBridge final : public rclcpp::Node {
 public:
  McuBridge():Node("mcu_bridge") {
    for(auto &counter:reasons_) counter.store(0);
    std::ifstream boot_file("/proc/sys/kernel/random/boot_id"); std::string boot;
    if(!(boot_file>>boot) || boot.size()!=36) throw std::runtime_error("cannot prove this Linux monotonic clock identity");
    clock_id_="linux-boot:"+boot;
    if(get_parameter("use_sim_time").as_bool()) throw std::runtime_error("MCU transport requires host monotonic time");
    rcl_interfaces::msg::ParameterDescriptor immutable; immutable.read_only=true;
    const auto device=declare_parameter<std::string>("device","",immutable);
    const int baud=declare_parameter<int>("baud",921600,immutable);
    allow_tx_=declare_parameter<bool>("allow_command_tx",false,immutable);
    clock_probe_=declare_parameter<bool>("enable_clock_probe",false,immutable);
    strict_watchdog_=declare_parameter<bool>("strict_device_watchdog",false,immutable);
    started_ns_=monotonic_ns();
    spatial_output_=declare_parameter<bool>("publish_device_spatial",false,immutable);
    geometry_id_=declare_parameter<std::string>("geometry_id","",immutable);
    imu_uncertainty_=declare_parameter<double>("imu_source_uncertainty_s",-1.,immutable);
    if(spatial_output_ && (!clock_probe_ || geometry_id_.empty()))
      throw std::runtime_error("device spatial output requires clock probes and calibrated geometry id");
    if(spatial_output_ && (!std::isfinite(imu_uncertainty_) || imu_uncertainty_<.001201 || imu_uncertainty_>=.002))
      throw std::runtime_error("measured IMU DRDY/ODR/filter delay uncertainty unavailable or cannot meet 2ms");
    parameter_guard_=add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &values){
      rcl_interfaces::msg::SetParametersResult result; result.successful=true;
      for(const auto &value:values) if(value.get_name()=="use_sim_time" && value.as_bool()) {
        result.successful=false; result.reason="MCU deadlines require host monotonic time";
      }
      return result;
    });
    if(device.empty()) throw std::runtime_error("set an explicit serial device; no implicit hardware selection");
    port_=std::make_unique<SerialPort>(device,static_cast<unsigned>(baud));
    rx_pub_=create_publisher<McuFrame>("mcu/rx",rclcpp::QoS(4).best_effort());
    sensor_rx_pub_=create_publisher<McuFrame>("mcu/sensors",rclcpp::SensorDataQoS());
    balance_pub_=create_publisher<companionbot_interfaces::msg::BalanceState>("state/balance",rclcpp::SensorDataQoS());
    imu_pub_=create_publisher<sensor_msgs::msg::Imu>("imu/data_raw",rclcpp::SensorDataQoS());
    diagnostic_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics",10);
    tx_sub_=create_subscription<McuFrame>("mcu/tx",rclcpp::QoS(8),[this](const McuFrame &msg){enqueue(msg);});
    publish_timer_=create_wall_timer(20ms,[this](){publish();});
    diagnostic_timer_=create_wall_timer(1s,[this](){diagnose();});
    worker_=std::thread([this](){run();});
    RCLCPP_INFO(get_logger(),"serial transport ready, command_tx=%s; MCU controls at 500 Hz locally",allow_tx_?"enabled":"disabled");
  }
  ~McuBridge() override { running_=false; if(worker_.joinable()) worker_.join(); }
 private:
  struct Pending { cb_frame frame; uint64_t deadline; };
  enum Rejection { ACCEPTED=0, TX_DISABLED, LINK_FAILED, DEVICE_STALE, HOST_DEADLINE,
    SESSION, MCU_DEADLINE, SCHEMA, QUEUE_FULL, SUPERSEDED, RX_SEQUENCE, RX_SCHEMA, HOST_CLOCK, REJECTION_COUNT };
  void reject(Rejection reason,uint64_t count=1) { rejected_+=count; reasons_[reason]+=count; }
  Rejection gate_locked(const Pending &p,uint64_t now) const {
    if(!allow_tx_) return TX_DISABLED;
    if(failed_) return LINK_FAILED;
    if(!rx_received_ || now-rx_received_>250000000ULL) return DEVICE_STALE;
    const std::size_t raw_size=20u+p.frame.length;
    const auto wire_ns=static_cast<uint64_t>(port_->transmission_time(raw_size+raw_size/254u+2u).count());
    if(p.deadline<=now || p.deadline-now>100000000ULL || p.deadline-now<=wire_ns) return HOST_DEADLINE;
    if(p.frame.session!=session_) return SESSION;
    // Conservative interval: device can have advanced since the last observation.
    const uint64_t elapsed=(now-rx_received_+wire_ns)/2000000ULL;
    return uint64_t(p.frame.tick)>=uint64_t(rx_tick_)+elapsed+1 &&
           uint64_t(p.frame.tick)<=uint64_t(rx_tick_)+125 ? ACCEPTED : MCU_DEADLINE;
  }
  void enqueue(const McuFrame &m) {
    Pending p{}; p.frame.type=m.kind; p.frame.length=static_cast<uint16_t>(m.payload.size());
    p.frame.session=m.session_id; p.frame.sequence=m.sequence_id; p.frame.tick=m.control_tick;
    p.deadline=m.host_deadline_monotonic_ns;
    if(m.host_clock_id!=clock_id_) { reject(HOST_CLOCK); return; }
    if(m.payload.size()>CB_WIRE_PAYLOAD) { reject(SCHEMA); return; }
    std::copy(m.payload.begin(),m.payload.end(),p.frame.payload);
    if(cb_wire_validate_command(&p.frame)!=CB_OK) { reject(SCHEMA); return; }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto reason=gate_locked(p,monotonic_ns());
    if(reason!=ACCEPTED) { reject(reason); return; }
    if(pending_.size()>=8 && p.frame.type!=CB_MSG_SAFETY) { reject(QUEUE_FULL); return; }
    if(p.frame.type==CB_MSG_SAFETY) {
      // Discard queued intentions before emergency arbitration; never mint heartbeats.
      reject(SUPERSEDED,pending_.size()); pending_.clear(); pending_.push_front(p);
    } else pending_.push_back(p);
  }
  void run() noexcept {
    try {
      cb_parser parser{}; cb_frame frame{}; uint8_t bytes[1024],encoded[CB_WIRE_ENCODED];
      while(running_) {
        bool pending;
        { std::lock_guard<std::mutex> lock(mutex_); pending=!pending_.empty(); }
        const auto n=port_->read_some(bytes,sizeof(bytes),pending?0:5);
        for(std::size_t i=0;i<n;i++) {
          const int result=cb_parser_feed(&parser,bytes[i],&frame);
          if(result<0) { crc_rejected_++; continue; }
          if(result!=1) continue;
          const bool status=frame.type==CB_MSG_STATUS && frame.length==CB_STATUS_BYTES;
          const bool sensor=frame.type==CB_MSG_SENSOR_STATUS && frame.length==CB_SENSOR_STATUS_BYTES;
          const bool clock=frame.type==CB_MSG_CLOCK_REPLY && frame.length==CB_CLOCK_REPLY_BYTES;
          if((!status && !sensor && !clock) || !frame.session) { reject(RX_SCHEMA); continue; }
          std::lock_guard<std::mutex> lock(mutex_);
          if(session_!=frame.session) {
            reject(SUPERSEDED,pending_.size()); pending_.clear();
            if(spatial_started_) throw std::runtime_error("MCU source epoch changed; restart spatial owner explicitly");
            session_=frame.session; have_rx_sequence_=false; have_sensor_sequence_=false; device_clock_.reset();
          }
          if(clock) {
            const auto nonce=cb_get_u32(frame.payload);
            const auto u64=[](const uint8_t *p){return uint64_t(cb_get_u32(p)) | (uint64_t(cb_get_u32(p+4))<<32);};
            if(probe_sent_ && nonce==probe_nonce_) {
              device_clock_.observe(static_cast<int64_t>(probe_sent_),u64(frame.payload+4),u64(frame.payload+12),static_cast<int64_t>(monotonic_ns()));
              probe_sent_=0;
            }
            continue;
          }
          if(sensor) {
            const auto *p=frame.payload;
            const uint64_t horizon=uint64_t(cb_get_u32(p+8))|(uint64_t(cb_get_u32(p+12))<<32);
            if(have_sensor_sequence_ && (frame.sequence<=sensor_sequence_ || frame.tick<=sensor_tick_ || horizon<=sensor_horizon_)) {
              reject(RX_SEQUENCE); continue;
            }
            sensor_sequence_=frame.sequence; sensor_tick_=frame.tick; sensor_horizon_=horizon; have_sensor_sequence_=true;
            sensor_latest_=frame; sensor_arrival_=monotonic_ns(); has_sensor_=true; continue;
          }
          if(have_rx_sequence_ && (frame.sequence<=rx_sequence_ || frame.tick<rx_tick_)) { reject(RX_SEQUENCE); continue; }
          rx_tick_=frame.tick; rx_sequence_=frame.sequence; have_rx_sequence_=true;
          rx_received_=monotonic_ns(); latest_=frame; has_latest_=true; received_++;
        }
        if(clock_probe_ && session_ && monotonic_ns()-last_probe_>=20000000ULL) {
          cb_frame probe{}; probe.type=CB_MSG_CLOCK_REQUEST; probe.length=4; probe.session=session_;
          probe.sequence=++probe_nonce_; cb_put_u32(probe.payload,probe_nonce_);
          const auto size=cb_frame_encode(&probe,encoded,sizeof(encoded));
          // Probe is diagnostic only: no reference, heartbeat, resume or arm.
          const auto sent_at=monotonic_ns();
          port_->write_all(encoded,size,std::chrono::steady_clock::now()+20ms);
          {std::lock_guard<std::mutex> lock(mutex_); probe_sent_=sent_at; last_probe_=sent_at;}
        }
        Pending p{}; bool send=false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if(!pending_.empty()) {
            p=pending_.front(); pending_.pop_front();
            const auto reason=gate_locked(p,monotonic_ns());send=reason==ACCEPTED;if(!send) reject(reason);
          }
        }
        if(send) {
          const auto length=cb_frame_encode(&p.frame,encoded,sizeof(encoded));
          if(!length) throw std::runtime_error("frame encoding failed");
          const auto now=monotonic_ns();
          if(p.deadline<=now) { reject(HOST_DEADLINE); continue; }
          const auto remaining=p.deadline-now;
          port_->write_all(encoded,length,std::chrono::steady_clock::now()+std::chrono::nanoseconds(remaining));
          sent_++;
        }
      }
    } catch(const std::exception &e) {
      std::lock_guard<std::mutex> lock(mutex_); error_=e.what(); failed_=true;
      reject(LINK_FAILED,pending_.size()); pending_.clear();
    }
  }
  void publish() {
    publish_sensor();
    cb_frame f{}; uint64_t arrival;
    { std::lock_guard<std::mutex> lock(mutex_);
      if(failed_) throw std::runtime_error(error_);
      if(strict_watchdog_ && ((!rx_received_ && monotonic_ns()-started_ns_>10000000000ULL) ||
        (rx_received_ && monotonic_ns()-rx_received_>250000000ULL)))
        throw std::runtime_error("required MCU status timeout; unarmed hardware graph must stop");
      if(!has_latest_) return;
      f=latest_; arrival=rx_received_; has_latest_=false;
    }
    McuFrame out; out.kind=f.type; out.session_id=f.session; out.sequence_id=f.sequence;
    out.control_tick=f.tick; out.host_deadline_monotonic_ns=arrival;
    out.host_clock_id=clock_id_;
    out.payload.assign(f.payload,f.payload+f.length); rx_pub_->publish(out);
  }
  void publish_sensor() {
    cb_frame frame{}; uint64_t arrival; std::optional<DeviceClock::Mapping> horizon,sample,available;
    const auto u64=[](const uint8_t *p){return uint64_t(cb_get_u32(p)) | (uint64_t(cb_get_u32(p+4))<<32);};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(!has_sensor_) return;
      frame=sensor_latest_; arrival=sensor_arrival_; has_sensor_=false;
      const auto current=static_cast<int64_t>(monotonic_ns());
      horizon=device_clock_.map(u64(frame.payload+8),current);
      sample=device_clock_.map(u64(frame.payload+16),current);
      available=device_clock_.map(u64(frame.payload+24),current);
    }
    McuFrame raw; raw.kind=frame.type; raw.session_id=frame.session; raw.sequence_id=frame.sequence;
    raw.control_tick=frame.tick; raw.host_deadline_monotonic_ns=arrival; raw.host_clock_id=clock_id_;
    raw.payload.assign(frame.payload,frame.payload+frame.length);
    if(horizon) {raw.device_time_mapped=true;raw.sample_horizon_monotonic_ns=horizon->monotonic_ns;raw.device_time_uncertainty_s=horizon->uncertainty_s;}
    sensor_rx_pub_->publish(raw);
    if(!spatial_output_) return;
    if(!horizon || !sample || !available) {spatial_unavailable_="clock_mapping_unavailable_or_exceeds_2ms"; return;}
    const auto current=static_cast<int64_t>(monotonic_ns());
    if(horizon->monotonic_ns-current>2000000LL || current-horizon->monotonic_ns>120000000LL) {
      spatial_unavailable_="source_future_or_stale"; return;
    }
    const auto *p=frame.payload;
    if(cb_get_u32(p)!=1 || (cb_get_u32(p+4)&7u)!=7u) {spatial_unavailable_="sensor_calibration_or_validity_unavailable"; return;}
    for(unsigned position=32;position<88;position+=4) if(!std::isfinite(cb_get_f32(p+position))) {
      spatial_unavailable_="nonfinite_sensor"; return;
    }
    for(unsigned position=112;position<128;position+=4) if(!std::isfinite(cb_get_f32(p+position))) {
      spatial_unavailable_="nonfinite_estimate"; return;
    }
    if(sample->monotonic_ns>available->monotonic_ns || available->monotonic_ns>horizon->monotonic_ns ||
      horizon->monotonic_ns-sample->monotonic_ns>5000000LL) {spatial_unavailable_="inconsistent_source_timestamps"; return;}
    const auto before=monotonic_ns(); const auto ros_time=now().nanoseconds(); const auto after=monotonic_ns();
    const auto offset=ros_time-static_cast<int64_t>(before+(after-before)/2);
    if(spatial_started_ && std::llabs(offset-ros_offset_)>1000000LL)
      throw std::runtime_error("ROS/system clock stepped; restart device spatial owner");
    ros_offset_=offset;
    companionbot_interfaces::msg::BalanceState out;
    out.header.stamp=rclcpp::Time(horizon->monotonic_ns+offset); out.header.frame_id="base_link";
    out.meta.contract_version=2; out.meta.source_id="stm32:g474";
    out.meta.source_epoch=clock_id_+":"+std::to_string(frame.session);
    out.meta.has_sequence=true; out.meta.sequence=frame.tick; out.meta.has_source_time=true;
    out.meta.source_time_s=u64(p+8)*1e-6; out.meta.clock_domain="mcu_monotonic";
    out.meta.clock_id="stm32-boot:"+std::to_string(frame.session); out.meta.time_semantics="control_sample";
    out.meta.received_at_s=arrival*1e-9; out.meta.received_clock_domain="host_monotonic"; out.meta.received_clock_id=clock_id_;
    out.spatial_contract_version=1; out.geometry_id=geometry_id_; out.ros_time_mapping_id="uart-four-timestamp:v1";
    out.ros_time_uncertainty_s=std::max({horizon->uncertainty_s,sample->uncertainty_s,available->uncertainty_s})+
      (after-before)*.5e-9+imu_uncertainty_;
    if(out.ros_time_uncertainty_s>.002) {spatial_unavailable_="ROS_pairing_uncertainty"; return;}
    out.roll_rad=cb_get_f32(p+72); out.roll_rate_rad_s=cb_get_f32(p+76);
    out.yaw_rad=cb_get_f32(p+80); out.yaw_rate_rad_s=cb_get_f32(p+84);
    out.traveled_distance_m=cb_get_f32(p+112); out.forward_velocity_m_s=cb_get_f32(p+116);
    out.pitch_rad=cb_get_f32(p+120); out.pitch_rate_rad_s=cb_get_f32(p+124);
    for(unsigned i=0;i<2;i++) {out.wheel_relative_angle_rad[i]=cb_get_f32(p+56+4*i); out.wheel_relative_velocity_rad_s[i]=cb_get_f32(p+64+4*i);}
    out.imu_sample_time_s=(sample->monotonic_ns+offset)*1e-9;
    out.imu_available_time_s=(available->monotonic_ns+offset)*1e-9;
    out.imu_measurement_age_s=(horizon->monotonic_ns-sample->monotonic_ns)*1e-9;
    out.imu_valid=true; out.encoder_valid=true; out.imu_stale=false;
    sensor_msgs::msg::Imu imu; imu.header.frame_id="imu_link"; imu.header.stamp=rclcpp::Time(sample->monotonic_ns+offset);
    imu.orientation_covariance[0]=-1; imu.angular_velocity_covariance[0]=-1; imu.linear_acceleration_covariance[0]=-1;
    imu.linear_acceleration.x=cb_get_f32(p+32); imu.linear_acceleration.y=cb_get_f32(p+36); imu.linear_acceleration.z=cb_get_f32(p+40);
    imu.angular_velocity.x=cb_get_f32(p+44); imu.angular_velocity.y=cb_get_f32(p+48); imu.angular_velocity.z=cb_get_f32(p+52);
    balance_pub_->publish(out); imu_pub_->publish(imu); spatial_started_=true; spatial_unavailable_.clear();
  }
  void diagnose() {
    diagnostic_msgs::msg::DiagnosticArray array; array.header.stamp=now();
    diagnostic_msgs::msg::DiagnosticStatus s; s.name=get_fully_qualified_name(); s.hardware_id="STM32 transport (unverified physical board)";
    std::lock_guard<std::mutex> lock(mutex_);
    const bool stale=!rx_received_ || monotonic_ns()-rx_received_>250000000ULL;
    s.level=failed_?2:stale?1:0; s.message=failed_?error_:stale?"awaiting fresh MCU status":"receiving MCU status";
    const auto add=[&s](const std::string &key,const std::string &value){diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=value;s.values.push_back(kv);};
    add("session",std::to_string(session_)); add("rx",std::to_string(received_.load())); add("tx",std::to_string(sent_.load()));
    add("rejected",std::to_string(rejected_.load())); add("framing_crc_rejected",std::to_string(crc_rejected_.load()));
    add("queued",std::to_string(pending_.size())); add("command_tx",allow_tx_?"true":"false");
    static const std::array<const char *,REJECTION_COUNT> names={"accepted","tx_disabled","link_failed","device_stale",
      "host_deadline","session","mcu_deadline","schema","queue_full","superseded","rx_sequence","rx_schema","host_clock"};
    for(std::size_t i=1;i<names.size();i++) add(std::string("rejected_")+names[i],std::to_string(reasons_[i].load()));
    add("hardware_execution_ready","false"); add("device_spatial_unavailable",spatial_unavailable_);
    add("clock_probe",clock_probe_?"true":"false");
    array.status.push_back(s); diagnostic_pub_->publish(array);
  }
  std::unique_ptr<SerialPort> port_;
  rclcpp::Publisher<McuFrame>::SharedPtr rx_pub_;
  rclcpp::Publisher<McuFrame>::SharedPtr sensor_rx_pub_;
  rclcpp::Publisher<companionbot_interfaces::msg::BalanceState>::SharedPtr balance_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::Subscription<McuFrame>::SharedPtr tx_sub_;
  rclcpp::TimerBase::SharedPtr publish_timer_,diagnostic_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
  std::thread worker_; std::atomic<bool> running_{true},failed_{false};
  std::atomic<uint64_t> received_{0},sent_{0},rejected_{0},crc_rejected_{0};
  std::array<std::atomic<uint64_t>,REJECTION_COUNT> reasons_{};
  std::mutex mutex_; std::deque<Pending> pending_; cb_frame latest_{};
  uint32_t session_=0,rx_tick_=0,rx_sequence_=0; uint64_t rx_received_=0;
  bool allow_tx_=false,has_latest_=false,have_rx_sequence_=false; std::string error_,clock_id_;
  bool clock_probe_=false,spatial_output_=false,has_sensor_=false;
  bool strict_watchdog_=false; uint64_t started_ns_{};
  std::atomic<bool> spatial_started_{false};
  cb_frame sensor_latest_{}; uint64_t sensor_arrival_{},probe_sent_{},last_probe_{};
  uint32_t probe_nonce_{}; int64_t ros_offset_{}; DeviceClock device_clock_;
  std::string geometry_id_,spatial_unavailable_="awaiting_sensors_and_mapping";
  double imu_uncertainty_=-1.; bool have_sensor_sequence_=false;
  uint32_t sensor_sequence_{},sensor_tick_{}; uint64_t sensor_horizon_{};
};
}  // namespace companionbot
int main(int argc,char **argv) {
  rclcpp::init(argc,argv); int result=0;
  try { rclcpp::spin(std::make_shared<companionbot::McuBridge>()); }
  catch(const std::exception &e) { RCLCPP_ERROR(rclcpp::get_logger("mcu_bridge"),"%s",e.what()); result=1; }
  rclcpp::shutdown(); return result;
}
