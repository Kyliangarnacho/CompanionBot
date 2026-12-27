// Analytic software fixture: synthetic measurements/TF are confined to this test.
// Loads the installed production plugin into the actual Nav2 LayeredCostmap.
#include "companionbot_social_navigation/surface_model.hpp"
#include <companionbot_perception/host_clock.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <pluginlib/class_loader.hpp>
#include <rcl/time.h>
#include <tf2_ros/buffer.h>
#include <cassert>
#include <chrono>
#include <functional>
#include <iostream>
#include <thread>

using namespace companionbot::social;
namespace cm=nav2_costmap_2d;
class PhysicalFixture : public cm::Layer {
 public:
  void onInitialize() override {enabled_=true;current_=true;}
  void reset() override {}
  bool isClearable() override {return false;}
  void updateBounds(double,double,double,double*,double*,double*,double*) override {}
  void updateCosts(cm::Costmap2D &map,int x0,int y0,int x1,int y1) override {
    for(auto pair:std::vector<std::pair<double,unsigned char>>{{1.,254},{1.1,253},{1.2,255}}) {
      unsigned int x,y;if(map.worldToMap(pair.first,2.,x,y) && int(x)>=x0 && int(x)<x1 && int(y)>=y0 && int(y)<y1)
        map.setCost(x,y,pair.second);
    }
  }
};
struct Fixture {
  pluginlib::ClassLoader<cm::Layer> loader{"nav2_costmap_2d","nav2_costmap_2d::Layer"};
  std::shared_ptr<nav2_util::LifecycleNode> node;
  std::shared_ptr<rclcpp::Node> driver;
  cm::LayeredCostmap parent{"odom",false,false};
  std::unique_ptr<tf2_ros::Buffer> tf;
  std::shared_ptr<cm::Layer> layer;
  std::shared_ptr<PhysicalFixture> physical;
  rclcpp::Publisher<Observations>::SharedPtr publisher;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::string topic,reason;
  uint64_t sequence{0};bool got_status{false};
  std::set<std::pair<uint64_t,std::string>> seen_status;
  int64_t next_stamp_ns{1000000000LL};
  explicit Fixture(bool shadow,bool rolling=false):parent("odom",rolling,false) {
    topic=shadow?"/social_fixture_shadow":"/social_fixture_active";
    rclcpp::NodeOptions options;options.parameter_overrides({rclcpp::Parameter("use_sim_time",true),
      rclcpp::Parameter("social_layer.shadow",shadow),rclcpp::Parameter("social_layer.observation_topic",topic)});
    node=std::make_shared<nav2_util::LifecycleNode>(shadow?"social_fixture_shadow":"social_fixture_active","",options);
    driver=std::make_shared<rclcpp::Node>(shadow?"social_driver_shadow":"social_driver_active");
    executor.add_node(node->get_node_base_interface());executor.add_node(driver);
    tf=std::make_unique<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped transform;transform.header.frame_id="odom";transform.child_frame_id="base_footprint";
    transform.transform.translation.x=1.;transform.transform.rotation.z=std::sqrt(.5);transform.transform.rotation.w=std::sqrt(.5);
    transform.header.stamp.sec=1;assert(tf->setTransform(transform,"fixture_only",false));
    transform.header.stamp.sec=10;assert(tf->setTransform(transform,"fixture_only",false));
    parent.resizeMap(160,160,.05,-4.,-4.);
    parent.setFootprint(cm::makeFootprintFromRadius(.174));
    physical=std::make_shared<PhysicalFixture>();parent.addPlugin(physical);
    auto group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    physical->initialize(&parent,"physical_fixture",tf.get(),node,group);
    layer=loader.createSharedInstance("companionbot_social_navigation::SocialLayer");parent.addPlugin(layer);
    layer->initialize(&parent,"social_layer",tf.get(),node,group);layer->activate();
    publisher=driver->create_publisher<Observations>(topic,rclcpp::QoS(1).reliable());
    status=driver->create_subscription<diagnostic_msgs::msg::DiagnosticArray>("social_layer/status",100,
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr a){
        for(const auto &s:a->status){reason=s.message;for(const auto &v:s.values)if(v.key=="sequence")sequence=std::stoull(v.value);got_status=true;seen_status.emplace(sequence,reason);}
      });
    spin_until([this](){return publisher->get_subscription_count()==1 && node->count_subscribers("social_layer/status")==1;});
  }
  ~Fixture(){layer->deactivate();executor.remove_node(driver);executor.remove_node(node->get_node_base_interface());}
  void spin_until(const std::function<bool()> &condition) {
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!condition() && std::chrono::steady_clock::now()<end){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}
    if(!condition())throw std::runtime_error("DDS fixture deadline: "+reason);
  }
  void clock(int64_t ns) {
    auto handle=node->get_clock()->get_clock_handle();
    assert(rcl_enable_ros_time_override(handle)==RCL_RET_OK);
    assert(rcl_set_ros_time_override(handle,ns)==RCL_RET_OK);
  }
  Observations frame(uint64_t seq,const std::string &epoch="epoch1",double px=2.) {
    Observations m;m.contract_version=1;m.available=true;m.header.frame_id="base_footprint";
    m.header.stamp.sec=next_stamp_ns/1000000000LL;m.header.stamp.nanosec=next_stamp_ns%1000000000LL;
    auto &s=m.source;s.contract_version=2;s.source_id="fixture_rgbd";s.source_epoch=epoch;s.has_sequence=true;s.sequence=seq;
    s.has_source_time=true;s.source_time_s=next_stamp_ns*1e-9;next_stamp_ns+=500000000LL;
    s.time_semantics="rgbd_acquisition";s.clock_domain="mujoco_sim";s.clock_id="fixture_sim";
    s.received_clock_domain="host_perf_counter";s.received_clock_id=companionbot::perception::host_clock_id();
    s.received_at_s=companionbot::perception::host_monotonic_seconds();m.velocity_frame_id="odom";
    companionbot_interfaces::msg::PersonObservation p;p.track_id=1;p.position_valid=true;p.confidence=.9;
    p.anchor="visible_torso_surface";p.position.x=px;p.position.z=1.;p.position_covariance={.0004,0,0,0,.0004,0,0,0,.0004};
    m.observations.push_back(p);return m;
  }
  void send(const Observations &m,const std::string &expected="fresh_surface") {
    std::cerr<<"fixture send epoch="<<m.source.source_epoch<<" seq="<<m.source.sequence
      <<" stamp="<<m.source.source_time_s<<" expected="<<expected<<"\n";
    clock(int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec+1000000);
    got_status=false;seen_status.clear();publisher->publish(m);
    spin_until([this,&m,&expected](){
      parent.updateMap(0,0,0);
      // With no old/new bounds Nav2 legitimately skips updateCosts. Invoke the
      // public cost phase too so an empty analytic fixture can observe status;
      // this operation only adds preferences and cannot hide missing clearing.
      layer->updateCosts(*parent.getCostmap(),0,0,160,160);
      executor.spin_some();return seen_status.count({m.source.sequence,expected})!=0;
    });
    std::cerr<<"fixture accepted reason="<<reason<<" seq="<<sequence<<"\n";
  }
  unsigned char cost(double x,double y) {
    unsigned int mx,my;assert(parent.getCostmap()->worldToMap(x,y,mx,my));return parent.getCostmap()->getCost(mx,my);
  }
  void only_physical() {
    auto *map=parent.getCostmap();std::vector<unsigned char> expected(map->getSizeInCellsX()*map->getSizeInCellsY(),0);
    for(auto pair:std::vector<std::pair<double,unsigned char>>{{1.,254},{1.1,253},{1.2,255}}){
      unsigned int x,y;if(map->worldToMap(pair.first,2.,x,y))expected[map->getIndex(x,y)]=pair.second;
    }
    assert(std::equal(expected.begin(),expected.end(),map->getCharMap()));
  }
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  {
    Fixture f(false);f.send(f.frame(0));
    assert(f.cost(1.,2.)==254 && f.cost(1.1,2.)==253 && f.cost(1.2,2.)==255);
    assert(f.cost(.8,2.)>0); // yaw+translation use acquisition TF, not raw base XY.
    f.send(f.frame(1,"epoch1",-2.));assert(f.cost(.8,2.)==0);assert(f.cost(.8,-2.)>0);
    assert(f.cost(1.,2.)==254 && f.cost(1.1,2.)==253 && f.cost(1.2,2.)==255);
    f.clock(f.node->get_clock()->now().nanoseconds()+200000001LL);f.parent.updateMap(0,0,0);assert(f.cost(.8,-2.)==0);assert(!f.layer->isCurrent());
    f.only_physical();
    auto empty=f.frame(2);empty.observations.clear();f.send(empty,"fresh_empty");assert(f.layer->isCurrent());
    // Cross TTL specifically between bounds and costs for an empty snapshot.
    double a=1e6,b=1e6,c=-1e6,d=-1e6;f.layer->updateBounds(0,0,0,&a,&b,&c,&d);
    f.clock(f.node->get_clock()->now().nanoseconds()+200000001LL);f.layer->updateCosts(*f.parent.getCostmap(),0,0,160,160);assert(!f.layer->isCurrent());
    f.send(f.frame(0,"epoch2"));assert(f.cost(.8,2.)>0);
    auto invalid=f.frame(1,"epoch2");invalid.observations[0].position_valid=false;
    f.send(invalid,"all_positions_rejected");assert(f.cost(.8,2.)==0);
    f.send(f.frame(2,"epoch2"));f.tf->clear();f.parent.updateMap(0,0,0);assert(f.cost(.8,2.)==0);assert(!f.layer->isCurrent());
    auto parameter=f.node->set_parameters_atomically({rclcpp::Parameter("social_layer.ttl_s",.3)});assert(!parameter.successful);
    f.layer->reset();f.parent.updateMap(0,0,0);assert(f.cost(.8,2.)==0);
    f.parent.resizeMap(80,80,.05,-2.,-2.);f.parent.updateMap(0,0,0);
    assert(f.driver->count_publishers("/cmd_vel")==0 && f.driver->count_publishers("/companionbot/navigation/cmd_vel")==0);
    std::cout<<"active plugin: TF, max/unknown, move/TTL/empty/epoch/invalid/TF loss/reset/resize, policy and no motion passed\n";
  }
  {
    Fixture f(true);f.send(f.frame(0));assert(f.cost(.8,2.)==0);
    f.only_physical();
    assert(f.cost(1.,2.)==254 && f.cost(1.1,2.)==253 && f.cost(1.2,2.)==255);
    f.clock(f.node->get_clock()->now().nanoseconds()+200000001LL);f.parent.updateMap(0,0,0);assert(f.cost(.8,2.)==0);assert(f.layer->isCurrent());
    std::cout<<"shadow plugin: master unchanged and unavailable semantics passed\n";
  }
  {
    Fixture f(false,true);f.send(f.frame(0));assert(f.cost(.8,2.)>0);
    f.parent.updateMap(2.,0,0);assert(f.cost(.8,2.)>0);
    auto empty=f.frame(1);empty.observations.clear();f.send(empty,"fresh_empty");f.only_physical();
    f.parent.updateMap(4.,0,0);assert(f.cost(.8,2.)==0);
    std::cout<<"rolling window: world coordinates preserved and old contributions cleared\n";
  }
  rclcpp::shutdown();
}
