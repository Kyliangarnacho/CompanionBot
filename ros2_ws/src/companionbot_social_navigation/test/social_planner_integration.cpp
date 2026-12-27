// Planning/BT software fixture, never a motion-authorizing sensor or action owner.
// Uses the installed production SocialLayer, Smac2D and official BT nodes.
#include "companionbot_social_navigation/surface_model.hpp"
#include <companionbot_perception/host_clock.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_smac_planner/smac_planner_2d.hpp>
#include <nav2_regulated_pure_pursuit_controller/regulation_functions.hpp>
#include <pluginlib/class_loader.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <rcl/time.h>
#include <tf2/utils.h>
#include <cassert>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <thread>

namespace cm = nav2_costmap_2d;
using companionbot::social::Observations;
class StaticFixture : public cm::Layer {
 public:
  void onInitialize() override { enabled_ = true; current_ = true; }
  void reset() override {}
  bool isClearable() override { return false; }
  void updateBounds(double, double, double, double *a, double *b, double *c, double *d) override {
    *a=-4.; *b=-3.; *c=4.; *d=3.;
  }
  void updateCosts(cm::Costmap2D &m, int, int, int, int) override {
    unsigned x,y; assert(m.worldToMap(0.,2.,x,y)); m.setCost(x,y,254);
  }
};
void set_clock(const rclcpp::Clock::SharedPtr &clock, int64_t stamp) {
  assert(rcl_enable_ros_time_override(clock->get_clock_handle())==RCL_RET_OK);
  assert(rcl_set_ros_time_override(clock->get_clock_handle(),stamp)==RCL_RET_OK);
}
struct PlannerFixture {
  pluginlib::ClassLoader<cm::Layer> loader{"nav2_costmap_2d","nav2_costmap_2d::Layer"};
  std::shared_ptr<cm::Costmap2DROS> map;
  std::shared_ptr<nav2_util::LifecycleNode> planner_node;
  std::shared_ptr<rclcpp::Node> driver;
  std::shared_ptr<cm::Layer> layer;
  rclcpp::Publisher<Observations>::SharedPtr publisher;
  rclcpp::executors::SingleThreadedExecutor executor;
  nav2_smac_planner::SmacPlanner2D planner;
  int64_t time_ns{1000000000LL}; uint64_t sequence{0};
  explicit PlannerFixture(const std::string &mode) {
    map=std::make_shared<cm::Costmap2DROS>("planning_"+mode,true);
    map->set_parameters({rclcpp::Parameter("plugins",std::vector<std::string>{}),
      rclcpp::Parameter("global_frame","map"),rclcpp::Parameter("width",8),
      rclcpp::Parameter("height",6),rclcpp::Parameter("origin_x",-4.),
      rclcpp::Parameter("origin_y",-3.),rclcpp::Parameter("resolution",.05),
      rclcpp::Parameter("robot_radius",.174),rclcpp::Parameter("footprint_padding",0.)});
    assert(map->on_configure(rclcpp_lifecycle::State())==nav2_util::CallbackReturn::SUCCESS);
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time",true),
      rclcpp::Parameter("GridBased.cost_travel_multiplier",2.),
      rclcpp::Parameter("GridBased.tolerance",.1),rclcpp::Parameter("GridBased.allow_unknown",false),
      rclcpp::Parameter("GridBased.smoother.max_iterations",1000),
      rclcpp::Parameter("GridBased.smoother.w_smooth",.3),rclcpp::Parameter("GridBased.smoother.w_data",.2),
      rclcpp::Parameter("GridBased.smoother.tolerance",1.e-10)});
    planner_node=std::make_shared<nav2_util::LifecycleNode>("planner_"+mode,"",options);
    driver=std::make_shared<rclcpp::Node>("planning_driver_"+mode);
    executor.add_node(driver); executor.add_node(map->get_node_base_interface());
    auto *parent=map->getLayeredCostmap();
    auto group=map->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto physical=std::make_shared<StaticFixture>(); parent->addPlugin(physical);
    physical->initialize(parent,"physical_fixture",map->getTfBuffer().get(),map,group);
    if(mode!="BASELINE") {
      map->declare_parameter("social_layer.shadow",mode=="SHADOW");
      map->declare_parameter("social_layer.observation_topic","/planning_fixture/"+mode);
      layer=loader.createSharedInstance("companionbot_social_navigation::SocialLayer");
      parent->addPlugin(layer);layer->initialize(parent,"social_layer",map->getTfBuffer().get(),map,group);
      layer->activate();
      publisher=driver->create_publisher<Observations>("/planning_fixture/"+mode,rclcpp::QoS(1).reliable());
      const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
      while(publisher->get_subscription_count()!=1 && std::chrono::steady_clock::now()<end) {
        executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      assert(publisher->get_subscription_count()==1);
    }
    set_clock(map->get_clock(),time_ns);set_clock(planner_node->get_clock(),time_ns);
    planner.configure(planner_node,"GridBased",map->getTfBuffer(),map);planner.activate();
    parent->updateMap(-3.,0.,0.);
  }
  ~PlannerFixture() {
    planner.deactivate();planner.cleanup();if(layer)layer->deactivate();
    executor.remove_node(driver);executor.remove_node(map->get_node_base_interface());
    map->on_cleanup(rclcpp_lifecycle::State());
  }
  void send(bool empty=false,int64_t age_at_update_ns=0) {
    time_ns+=100000000LL; set_clock(map->get_clock(),time_ns);set_clock(planner_node->get_clock(),time_ns);
    Observations m;m.contract_version=1;m.available=true;m.header.frame_id="map";
    m.header.stamp=rclcpp::Time(time_ns);m.velocity_frame_id="odom";
    auto &s=m.source;s.contract_version=2;s.source_id="software_fixture";s.source_epoch="planning_fixture_epoch";
    s.has_sequence=true;s.sequence=sequence++;s.has_source_time=true;s.source_time_s=time_ns*1e-9;
    s.time_semantics="rgbd_acquisition";s.clock_domain="mujoco_sim";s.clock_id="fixture_only";
    s.received_clock_domain="host_perf_counter";s.received_clock_id=companionbot::perception::host_clock_id();
    s.received_at_s=companionbot::perception::host_monotonic_seconds();
    if(!empty) {
      companionbot_interfaces::msg::PersonObservation p;p.track_id=1;p.position_valid=true;p.confidence=.9;
      p.anchor="visible_torso_surface";p.position.z=1.;
      p.position_covariance={.0004,0,0,0,.0004,0,0,0,.0004};m.observations.push_back(p);
    }
    publisher->publish(m);
    // One sequence is published exactly once; discovery is proven beforehand.
    for(int i=0;i<10;++i) { executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2)); }
    time_ns+=age_at_update_ns;
    set_clock(map->get_clock(),time_ns);set_clock(planner_node->get_clock(),time_ns);
    map->getLayeredCostmap()->updateMap(-3.,0.,0.);
  }
  nav_msgs::msg::Path path() {
    geometry_msgs::msg::PoseStamped a,b;a.header.frame_id=b.header.frame_id="map";
    a.pose.position.x=-3.;b.pose.position.x=3.;a.pose.orientation.w=1.;
    b.pose.orientation.z=std::sin(.7);b.pose.orientation.w=std::cos(.7);
    auto result=planner.createPlan(a,b,[](){return false;});assert(!result.poses.empty());
    assert(result.poses.back().pose.orientation==b.pose.orientation);return result;
  }
};
double min_distance(const nav_msgs::msg::Path &path) {
  double d=1.e9;for(const auto &p:path.poses)d=std::min(d,std::hypot(p.pose.position.x,p.pose.position.y));return d;
}
bool same_path(const nav_msgs::msg::Path &a,const nav_msgs::msg::Path &b) {
  if(a.poses.size()!=b.poses.size())return false;
  for(size_t i=0;i<a.poses.size();++i) {
    if(a.poses[i].pose!=b.poses[i].pose)return false;
  }
  return true;
}
// Deterministic source-clock phase test. Real DDS, production SocialLayer and
// installed Smac; updateMap is explicit, not a claimed timer/real-time bound.
void deadline_cache_test(const nav_msgs::msg::Path &baseline) {
  for(const int hz:{2,20}) {
    PlannerFixture fixture("CACHE_"+std::to_string(hz));
    fixture.send(false,190000000LL);
    assert(fixture.map->getLayeredCostmap()->isCurrent());
    const auto fresh=fixture.path();assert(!same_path(baseline,fresh));
    fixture.time_ns+=11000000LL;
    set_clock(fixture.map->get_clock(),fixture.time_ns);
    set_clock(fixture.planner_node->get_clock(),fixture.time_ns);
    // The read occurs 11ms after update, before either 50ms or 500ms period.
    assert(fixture.map->getLayeredCostmap()->isCurrent());
    const auto stale=fixture.path();assert(same_path(fresh,stale));
    assert(rclcpp::Time(stale.header.stamp).nanoseconds()==fixture.time_ns);
    fixture.map->getLayeredCostmap()->updateMap(-3.,0.,0.);
    assert(!fixture.map->getLayeredCostmap()->isCurrent());
    assert(same_path(baseline,fixture.path()));
    std::cout<<"DEADLINE_CACHE update_hz="<<hz<<" update_source_age_ns=190000000"
      <<" planner_read_source_age_ns=201000000 cached_current=true"
      <<" stale_social_path_exact=true explicit_update_clears=true motion_qualified=false\n";
  }
}
void rpp_cost_semantics_test(const std::shared_ptr<cm::Costmap2DROS> &physical_map) {
  namespace rpp=nav2_regulated_pure_pursuit_controller;
  // Canonical nav2.yaml values. Direct installed-header call, no controller or
  // velocity publisher. A software cost has no provenance in RPP's interface.
  rpp::Parameters params{};params.inflation_cost_scaling_factor=4.;
  params.cost_scaling_dist=.35;params.cost_scaling_gain=.8;
  const auto free=rpp::heuristics::costConstraint(.2,0.,physical_map,&params);
  const auto social=rpp::heuristics::costConstraint(.2,220.,physical_map,&params);
  assert(free==.2 && social<free);
  std::cout<<"RPP_COST free_cost=0 free_speed_m_s="<<free
    <<" merged_social_cost=220 inferred_speed_m_s="<<social
    <<" provenance_available=false global_only_preserves_local_physical_semantics=true\n";
}
struct BTState {
  int planner_starts{0},follow_starts{0},follow_halts{0},follow_ticks{0};
  bool valid{false},updated{false};
};
class MockPlanner : public BT::StatefulActionNode {
 public:
  MockPlanner(const std::string &n,const BT::NodeConfig &c,BTState *s):BT::StatefulActionNode(n,c),state(s) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
    BT::OutputPort<nav_msgs::msg::Path>("path"),BT::InputPort<std::string>("planner_id"),BT::OutputPort<int>("error_code_id")};}
  BT::NodeStatus onStart() override {++state->planner_starts;remaining=3;return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {
    if(--remaining)return BT::NodeStatus::RUNNING;
    nav_msgs::msg::Path p;p.header.stamp.sec=state->planner_starts;
    p.poses.push_back(getInput<geometry_msgs::msg::PoseStamped>("goal").value());setOutput("path",p);
    state->valid=true;state->updated=false;return BT::NodeStatus::SUCCESS;
  }
  void onHalted() override {}
 private: BTState *state;int remaining{0};
};
class MockFollow : public BT::StatefulActionNode {
 public:
  MockFollow(const std::string &n,const BT::NodeConfig &c,BTState *s):BT::StatefulActionNode(n,c),state(s) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<nav_msgs::msg::Path>("path"),
    BT::InputPort<std::string>("controller_id"),BT::OutputPort<int>("error_code_id")};}
  BT::NodeStatus onStart() override {++state->follow_starts;return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {++state->follow_ticks;return BT::NodeStatus::RUNNING;}
  void onHalted() override {++state->follow_halts;}
 private: BTState *state;
};
void bt_test(const std::string &xml) {
  auto node=std::make_shared<rclcpp::Node>("replanning_bt_fixture");
  node->declare_parameter("goal_reached_tol",.6);node->declare_parameter("robot_base_frame","base_footprint");
  // This synchronous software fixture preloads its own static transform;
  // it has no TF listener thread to wait on. Production tolerance is unchanged.
  node->declare_parameter("transform_tolerance",0.);
  auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto pose=[&](double x) {geometry_msgs::msg::TransformStamped t;t.header.frame_id="map";
    t.child_frame_id="base_footprint";t.transform.rotation.w=1.;t.transform.translation.x=x;
    assert(tf->setTransform(t,"fixture_only",true));};
  pose(0.);BTState state;BT::BehaviorTreeFactory factory;
  for(const auto &lib:{"pipeline_sequence_bt_node","rate_controller_bt_node","path_expiring_timer_condition","goal_reached_condition_bt_node"})
    factory.registerFromPlugin(std::string("/opt/ros/jazzy/lib/libnav2_")+lib+".so");
  factory.registerSimpleCondition("GlobalUpdatedGoal",[&](BT::TreeNode &){return state.updated?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;});
  factory.registerSimpleCondition("IsPathValid",[&](BT::TreeNode &){return state.valid?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;},
    {BT::InputPort<nav_msgs::msg::Path>("path")});
  factory.registerNodeType<MockPlanner>("ComputePathToPose",&state);factory.registerNodeType<MockFollow>("FollowPath",&state);
  factory.registerSimpleAction("ControllerSelector",[](BT::TreeNode &n){n.setOutput("selected_controller",std::string("FollowPath"));return BT::NodeStatus::SUCCESS;},
    {BT::OutputPort<std::string>("selected_controller"),BT::InputPort<std::string>("default_controller"),BT::InputPort<std::string>("topic_name")});
  factory.registerSimpleAction("PlannerSelector",[](BT::TreeNode &n){n.setOutput("selected_planner",std::string("GridBased"));return BT::NodeStatus::SUCCESS;},
    {BT::OutputPort<std::string>("selected_planner"),BT::InputPort<std::string>("default_planner"),BT::InputPort<std::string>("topic_name")});
  auto bb=BT::Blackboard::create();bb->set("node",node);bb->set("tf_buffer",tf);
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";goal.pose.position.x=3.;goal.pose.orientation.w=1.;
  bb->set("goal",goal);bb->set("path",nav_msgs::msg::Path{});auto tree=factory.createTreeFromFile(xml,bb);
  auto run=[&](double seconds){const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    while(std::chrono::steady_clock::now()<end){assert(tree.tickOnce()==BT::NodeStatus::RUNNING);std::this_thread::sleep_for(std::chrono::milliseconds(10));}};
  run(1.7);const int far=state.planner_starts;assert(far>=2 && far<=4);
  assert(state.follow_starts==1 && state.follow_halts==0 && state.follow_ticks>100);
  pose(2.5);run(1.2);assert(state.planner_starts==far); // no final-heading reset merely due timer
  state.valid=false;run(.65);assert(state.planner_starts==far+1); // physical invalid still replans
  state.updated=true;run(.65);assert(state.planner_starts==far+2); // new goal bypasses near-goal suppression
  assert(state.follow_starts==1 && state.follow_halts==0);tree.haltTree();assert(state.follow_halts==1);
  std::cout<<"BT far_plans="<<far<<" near_timer_plans=0 physical_invalid_plans=1 changed_goal_plans=1 follow_starts=1 follow_halts_after_cancel=1\n";
}
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);assert(argc>=2);
  {
    PlannerFixture baseline("BASELINE");const auto b=baseline.path();
    rpp_cost_semantics_test(baseline.map);
    deadline_cache_test(b);
    PlannerFixture shadow("SHADOW");shadow.send();const auto h=shadow.path();assert(same_path(b,h));
    PlannerFixture social("SOCIAL");social.send();const auto s=social.path();
    assert(!same_path(b,s));assert(min_distance(s)>min_distance(b)+.2);
    unsigned x,y;assert(social.map->getCostmap()->worldToMap(0.,2.,x,y));assert(social.map->getCostmap()->getCost(x,y)==254);
    // Actual social expiration removes only this layer; geometry remains.
    social.time_ns+=200000001LL;set_clock(social.map->get_clock(),social.time_ns);
    social.map->getLayeredCostmap()->updateMap(-3.,0.,0.);assert(same_path(b,social.path()));
    assert(social.map->getCostmap()->getCost(x,y)==254);
    social.send(true);assert(same_path(b,social.path()));
    assert(social.driver->count_publishers("/companionbot/navigation/cmd_vel")==0);
    std::cout<<"PLANNER baseline_nearest_surface_m="<<min_distance(b)<<" shadow_nearest_surface_m="<<min_distance(h)
      <<" social_nearest_surface_m="<<min_distance(s)<<" baseline_points="<<b.poses.size()<<" social_points="<<s.poses.size()
      <<" ttl_clears=true static_254_preserved=true final_goal_quaternion_exact=true\n";
    if(argc>=3){std::ofstream out(argv[2]);out<<"mode,index,x,y\n";
      for(const auto &entry:std::vector<std::pair<std::string,nav_msgs::msg::Path>>{{"BASELINE",b},{"SHADOW",h},{"SOCIAL",s}})
        for(size_t i=0;i<entry.second.poses.size();++i)out<<entry.first<<','<<i<<','<<entry.second.poses[i].pose.position.x<<','<<entry.second.poses[i].pose.position.y<<'\n';}
  }
  bt_test(argv[1]);rclcpp::shutdown();
}
