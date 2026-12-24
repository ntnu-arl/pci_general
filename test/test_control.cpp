#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <planner_msgs/srv/pci_global.hpp>
#include <planner_msgs/srv/pci_geofence.hpp>
#include <planner_msgs/srv/pci_search.hpp>
#include <planner_msgs/srv/pci_to_waypoint.hpp>
#include <planner_msgs/srv/planner_geofence.hpp>
#include <planner_msgs/srv/planner_request_path.hpp>
#include <planner_msgs/srv/planner_search.hpp>
#include <planner_semantic_msgs/msg/semantic_point.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <visualization_msgs/srv/get_interactive_markers.hpp>
#include <planner_msgs/srv/pci_set_homing_pos.hpp>
#include <planner_msgs/srv/planner_global.hpp>
#include <planner_msgs/srv/planner_go_to_waypoint.hpp>
#include <planner_msgs/srv/planner_set_homing_pos.hpp>
#include <planner_msgs/srv/planner_set_planning_mode.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <planner_msgs/srv/pci_initialization.hpp>
#include <planner_msgs/srv/pci_trigger.hpp>
#include <planner_msgs/srv/planner_srv.hpp>
#include <planner_msgs/srv/planner_homing.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "pci_general/pci_general.h"

namespace {
using namespace std::chrono_literals;
using Plan = planner_msgs::srv::PlannerSrv;
using Home = planner_msgs::srv::PlannerHoming;
using Init = planner_msgs::srv::PciInitialization;
using Trigger = std_srvs::srv::Trigger;
using Start = planner_msgs::srv::PciTrigger;
using Path = nav_msgs::msg::Path;
using Odom = nav_msgs::msg::Odometry;
using Clock = rosgraph_msgs::msg::Clock;
using Text = std_msgs::msg::String;
using Flag = std_msgs::msg::Bool;
using Steady = std::chrono::steady_clock;

class Control : public testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr peer, node;
  std::unique_ptr<explorer::PlannerControlInterface> pci;
  rclcpp::Publisher<Clock>::SharedPtr clock;
  rclcpp::Publisher<Odom>::SharedPtr odom;
  rclcpp::Publisher<Flag>::SharedPtr heartbeat;
  bool enabled = true;
  rclcpp::Service<Plan>::SharedPtr planner;
  rclcpp::Service<Home>::SharedPtr homing;
  rclcpp::Subscription<Path>::SharedPtr tracker;
  rclcpp::Subscription<Text>::SharedPtr state;
  rclcpp::Subscription<Flag>::SharedPtr stop;
  rclcpp::Client<Init>::SharedPtr init;
  rclcpp::Client<Start>::SharedPtr custom;
  rclcpp::Client<Trigger>::SharedPtr single, automatic, cancel, go_home;
  std::vector<Path> paths;
  std::vector<std::shared_ptr<rmw_request_id_t>> ids;
  std::vector<int> modes;
  int stops = 0, overrides = 0;
  std::string phase;
  int64_t simulated = 10000000000;
  Odom pose;
  bool streaming = true;
  bool require_map = false;
  bool ground_mode = false;
  bool owl_guards = false;
  bool camera_pitch = false;
  bool sensing = false;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr integrated;

  void SetUp() override {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"use_sim_time", true}, {"request_timeout", 0.45},
        {"odometry_timeout", 0.25}, {"tracking_timeout", 1.5}});
    if (ground_mode) options.append_parameter_override("robot_type", "kGround");
    if (camera_pitch) options.append_parameter_override("camera_pitch_control", true);
    if (owl_guards) {
      options.append_parameter_override("goal_speed_tolerance", 0.1);
      options.append_parameter_override("tilt_limit_rad", 0.5235987755982988);
    }
    if (require_map) {
      options.append_parameter_override("integrated_cloud_frame", "lidar");
      options.append_parameter_override("integrated_cloud_timeout", 0.15);
    }
    node = std::make_shared<rclcpp::Node>("pci", options);
    peer = std::make_shared<rclcpp::Node>("simulator");
    pci = std::make_unique<explorer::PlannerControlInterface>(
        node, std::make_shared<explorer::PCIGeneral>(node));
    executor.add_node(peer);
    executor.add_node(node);
    pose.header.frame_id = "world";
    pose.pose.pose.orientation.w = 1.0;
    integrated = peer->create_publisher<std_msgs::msg::Header>("integrated_cloud", 1);
    clock = peer->create_publisher<Clock>("/clock", rclcpp::ClockQoS());
    heartbeat = peer->create_publisher<Flag>("controller/ready", rclcpp::QoS(1).transient_local());
    odom = peer->create_publisher<Odom>("odometry", rclcpp::SensorDataQoS());
    planner = peer->create_service<Plan>("planner_server",
        [this](std::shared_ptr<rmw_request_id_t> id, Plan::Request::SharedPtr request) {
          ids.push_back(id);
          EXPECT_EQ(request->header.frame_id, "world");
          modes.push_back(request->bound_mode);
        });
    homing = peer->create_service<Home>("planner_homing_server",
        [this](Home::Request::SharedPtr, Home::Response::SharedPtr) { ++overrides; });
    tracker = peer->create_subscription<Path>("gbplanner_path", 5,
        [this](const Path& path) { paths.push_back(path); });
    stop = peer->create_subscription<Flag>("planner_control_interface/stop_request", 5,
        [this](const Flag& msg) { EXPECT_TRUE(msg.data); ++stops; });
    state = peer->create_subscription<Text>("planner_control_interface/state",
        rclcpp::QoS(1).transient_local(), [this](const Text& msg) { phase = msg.data; });
    init = peer->create_client<Init>("pci_initialization_trigger");
    custom = peer->create_client<Start>("planner_control_interface_trigger");
    const std::string prefix = "planner_control_interface/std_srvs/";
    single = peer->create_client<Trigger>(prefix + "single_planning");
    automatic = peer->create_client<Trigger>(prefix + "automatic_planning");
    cancel = peer->create_client<Trigger>(prefix + "stop");
    go_home = peer->create_client<Trigger>(prefix + "homing_trigger");
    ASSERT_TRUE(wait([&] {
      return init->service_is_ready() && single->service_is_ready() && go_home->service_is_ready()
          && automatic->service_is_ready() && cancel->service_is_ready() && custom->service_is_ready()
          && odom->get_subscription_count() && clock->get_subscription_count() &&
          tracker->get_publisher_count() && stop->get_publisher_count() && phase == "idle";
    }));
    spin(50ms);
  }

  void update() {
    if (streaming) {
      simulated += 4000000;
      Clock tick;
      tick.clock = rclcpp::Time(simulated);
      clock->publish(tick);
      Flag flag;
      flag.data = enabled;
      heartbeat->publish(flag);
      pose.header.stamp = tick.clock;
      odom->publish(pose);
      if (sensing) {
        std_msgs::msg::Header header;
        header.frame_id = "lidar";
        header.stamp = tick.clock;
        integrated->publish(header);
      }
    }
    executor.spin_some();
    std::this_thread::sleep_for(4ms);
  }

  template <class Condition> bool wait(Condition condition) {
    auto end = Steady::now() + 3s;
    while (!condition() && Steady::now() < end) update();
    return condition();
  }

  void spin(std::chrono::milliseconds duration) {
    const auto end = Steady::now() + duration;
    while (Steady::now() < end) update();
  }

  template <class Service>
  bool call(const std::shared_ptr<rclcpp::Client<Service>>& client,
            typename Service::Request request = typename Service::Request{}) {
    auto future = client->async_send_request(std::make_shared<typename Service::Request>(request));
    if (!wait([&] { return future.wait_for(0s) == std::future_status::ready; })) {
      throw std::runtime_error("Control service timed out");
    }
    return future.get()->success;
  }

  void initialize() {
    ASSERT_TRUE(call(init));
    ASSERT_TRUE(wait([&] { return paths.size() == 1; }));
    const auto& path = paths.front();
    ASSERT_EQ(path.poses.size(), 4u);
    EXPECT_EQ(path.header.frame_id, "world");
    for (const auto& waypoint : path.poses) EXPECT_EQ(waypoint.header, path.header);
    EXPECT_DOUBLE_EQ(path.poses[1].pose.position.z, 1.7);
    EXPECT_DOUBLE_EQ(path.poses.back().pose.position.z, 1.5);
    EXPECT_DOUBLE_EQ(path.poses.back().pose.position.x, 0.5);
    EXPECT_FALSE(call(single));
    pose.pose.pose = path.poses.back().pose;
    ASSERT_TRUE(wait([&] { return phase == "ready"; }));
    EXPECT_FALSE(call(init));
  }

  void reply(size_t index, double dx, int status = Plan::Response::K_FORWARD) {
    auto response = Plan::Response();
    response.status = status;
    response.planning_bound_mode = modes.at(index);
    if (dx != 0) {
      response.path = {pose.pose.pose, pose.pose.pose};
      response.path.back().position.x += dx;
    }
    planner->send_response(*ids.at(index), response);
  }
};

class CargoControl : public Control {
 protected:
  void SetUp() override {
    camera_pitch = true;
    Control::SetUp();
  }
};

TEST_F(CargoControl, RequiresFreshCameraFeedbackAndMatchingFinalPitch) {
  using Joint = sensor_msgs::msg::JointState;
  auto camera = peer->create_publisher<Joint>("cam_pitch", 1);
  ASSERT_TRUE(wait([&] { return camera->get_subscription_count() == 1; }));
  Joint joint;
  joint.name = {"other"};
  joint.position = {0.};
  camera->publish(joint);
  spin(30ms);
  EXPECT_FALSE(call(init));
  joint.name.push_back("camera_joint_pitch");
  joint.position.push_back(std::numeric_limits<double>::quiet_NaN());
  camera->publish(joint);
  spin(30ms);
  EXPECT_FALSE(call(init));
  joint.position.back() = .25;
  camera->publish(joint);
  spin(30ms);
  ASSERT_TRUE(call(init));
  ASSERT_TRUE(wait([&] { return paths.size() == 1; }));
  pose.pose.pose = paths.back().poses.back().pose;
  spin(90ms);
  EXPECT_EQ(phase, "initializing");
  joint.position.back() = -.19;
  camera->publish(joint);
  ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  spin(1550ms);
  EXPECT_FALSE(call(single));
}

class OwlControl : public Control {
 protected:
  void SetUp() override {
    owl_guards = true;
    Control::SetUp();
  }
};

TEST_F(OwlControl, ContinuesOnlyAfterSlowingInsideTheGoalTolerance) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2 && phase == "tracking"; }));
  pose.pose.pose = paths.back().poses.back().pose;
  pose.pose.pose.position.x -= .2;
  // 0.5 m/s across the position tolerance, with an empty odometry Twist.
  for (int i = 0; i < 40; ++i) {
    pose.pose.pose.position.x += .002;
    update();
  }
  EXPECT_EQ(ids.size(), 1u);
  EXPECT_EQ(phase, "tracking");
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  EXPECT_EQ(stops, 0);
}

TEST_F(OwlControl, ExcessTiltStopsTrackingAndBlocksRestartUntilUpright) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  auto& q = pose.pose.pose.orientation;
  q.z = 1.; q.w = 0.;  // Large yaw alone must not trip the guard.
  spin(80ms);
  EXPECT_EQ(stops, 0);
  q.z = 0.; q.x = .6; q.w = .8;
  ASSERT_TRUE(wait([&] { return phase == "tilt_limit" && stops == 1; }));
  EXPECT_FALSE(call(automatic));
  spin(80ms);
  EXPECT_EQ(stops, 1);
  q.x = 0.; q.w = 1.;
  spin(50ms);
  EXPECT_EQ(ids.size(), 1u);
  EXPECT_TRUE(call(automatic));
}

TEST_F(OwlControl, TiltCancelsOutstandingReply) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  pose.pose.pose.orientation.y = .6;
  pose.pose.pose.orientation.w = .8;
  ASSERT_TRUE(wait([&] { return phase == "tilt_limit" && stops == 1; }));
  reply(0, 2);
  spin(100ms);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(stops, 1);
}

class LidarControl : public Control {
 protected:
  void SetUp() override {
    require_map = true;
    Control::SetUp();
  }
};

TEST_F(LidarControl, RequiresFreshMappedInputAndStopsUntilRestart) {
  ASSERT_FALSE(call(init));
  std_msgs::msg::Header invalid;
  invalid.frame_id = "wrong";
  invalid.stamp = pose.header.stamp;
  integrated->publish(invalid);
  spin(25ms);
  EXPECT_FALSE(call(init));
  sensing = true;
  spin(40ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2 && phase == "tracking"; }));
  sensing = false;
  ASSERT_TRUE(wait([&] { return phase == "lidar_stale" && stops == 1; }));
  EXPECT_FALSE(call(single));
  EXPECT_FALSE(call(go_home));
  sensing = true;
  spin(100ms);
  EXPECT_EQ(paths.size(), 2u);
  EXPECT_EQ(ids.size(), 1u);
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  sensing = false;
  ASSERT_TRUE(wait([&] { return phase == "lidar_stale" && stops == 2; }));
  reply(1, 2);
  spin(50ms);
  EXPECT_EQ(paths.size(), 2u);
}

TEST_F(LidarControl, TreeHoldWaitsForANewScanAndKeepsTheWatchdogActive) {
  sensing = true;
  spin(40ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  sensing = false;
  Plan::Response hold;
  hold.status = Plan::Response::K_AUTO_CUSTOM_PATH;
  hold.planning_bound_mode = modes.at(0);
  hold.path = {pose.pose.pose};
  planner->send_response(*ids.at(0), hold);
  ASSERT_TRUE(wait([&] { return phase == "lidar_stale" && stops == 1; }));
  sensing = true;
  spin(75ms);
  EXPECT_EQ(ids.size(), 1u);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(stops, 1);
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
}

TEST_F(LidarControl, BoundRetryNeedsAScanCapturedAfterTheDecision) {
  sensing = true;
  spin(40ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  sensing = false;
  spin(15ms);
  std_msgs::msg::Header delayed;
  delayed.frame_id = "lidar";
  delayed.stamp = pose.header.stamp;
  spin(10ms);
  reply(0, 0);
  ASSERT_TRUE(wait([&] { return phase == "planning_1"; }));
  integrated->publish(delayed);
  spin(45ms);
  EXPECT_EQ(ids.size(), 1u);
  sensing = true;
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  EXPECT_EQ(modes.at(1), Plan::Request::K_RELAXED_BOUND);
  reply(1, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2 && phase == "tracking"; }));
  EXPECT_EQ(stops, 0);
}

TEST_F(LidarControl, ArrivalBeforeNextScanDefersAutomaticReplanning) {
  sensing = true;
  spin(40ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  sensing = false;
  reply(0, .01);
  ASSERT_TRUE(wait([&] { return phase == "tracking"; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return phase == "planning_0"; }));
  spin(40ms);
  EXPECT_EQ(ids.size(), 1u);
  sensing = true;
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  EXPECT_EQ(modes.back(), Plan::Request::K_EXTENDED_BOUND);
  EXPECT_EQ(stops, 0);
  ASSERT_TRUE(call(cancel));
  ASSERT_TRUE(wait([&] { return phase == "stopped"; }));
}

TEST_F(LidarControl, ClockSkewCannotReuseTheLastMappedScan) {
  sensing = true;
  spin(40ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  sensing = false;
  std_msgs::msg::Header ahead;
  ahead.frame_id = "lidar";
  ahead.stamp = rclcpp::Time(simulated + 100000000);
  integrated->publish(ahead);
  spin(15ms);
  reply(0, 0);
  ASSERT_TRUE(wait([&] { return phase == "planning_1"; }));
  spin(50ms);
  EXPECT_EQ(ids.size(), 1u);
  sensing = true;
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  EXPECT_EQ(modes.at(1), Plan::Request::K_RELAXED_BOUND);
  EXPECT_EQ(stops, 0);
}

TEST_F(LidarControl, FreshScanContinuesTreeAndStopCancelsWaitingBound) {
  sensing = true;
  spin(40ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  Plan::Response hold;
  hold.status = Plan::Response::K_AUTO_CUSTOM_PATH;
  hold.planning_bound_mode = modes.at(0);
  hold.path = {pose.pose.pose};
  planner->send_response(*ids.at(0), hold);
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  EXPECT_EQ(modes.at(1), Plan::Request::K_EXTENDED_BOUND);
  sensing = false;
  reply(1, 0);
  ASSERT_TRUE(wait([&] { return phase == "planning_1"; }));
  ASSERT_TRUE(call(cancel));
  sensing = true;
  ASSERT_TRUE(wait([&] { return stops == 1 && phase == "stopped"; }));
  spin(80ms);
  EXPECT_EQ(ids.size(), 2u);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(stops, 1);
}

// Exercise PCI sequencing independently of the simulated vehicle's tracker.
class GroundMode : public Control {
 protected:
  void SetUp() override {
    ground_mode = true;
    require_map = true;
    sensing = true;
    Control::SetUp();
  }
};

TEST_F(GroundMode, RepeatedInitializationAndAutomaticRetryAfterThreeEmptyBounds) {
  for (size_t sweep = 1; sweep <= 2; ++sweep) {
    ASSERT_TRUE(call(init));
    ASSERT_TRUE(wait([&] { return paths.size() == sweep; }));
    pose.pose.pose = paths.back().poses.back().pose;
    ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  }
  ASSERT_TRUE(call(automatic));
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(wait([&] { return ids.size() == i + 1; }));
    EXPECT_EQ(modes.at(i), int(i));
    reply(i, 0);
  }
  ASSERT_TRUE(wait([&] { return ids.size() == 4; }));
  EXPECT_EQ(modes.at(3), 0);
  EXPECT_EQ(paths.size(), 2u);
  reply(3, 2.);
  ASSERT_TRUE(wait([&] { return paths.size() == 3 && phase == "tracking"; }));
  ASSERT_TRUE(call(cancel));
  ASSERT_TRUE(wait([&] { return phase == "stopped"; }));
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 5; }));
  reply(4, 0., Plan::Response::K_HOMING);
  ASSERT_TRUE(wait([&] { return phase == "tree_finished"; }));
  spin(80ms);
  EXPECT_EQ(ids.size(), 5u);
}

TEST_F(GroundMode, HomingKeepsTheOverrideAcrossThreeDeferredTurns) {
  ASSERT_TRUE(call(init));
  ASSERT_TRUE(wait([&] { return paths.size() == 1; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 6.);
  ASSERT_TRUE(wait([&] { return paths.size() == 2 && phase == "tracking"; }));
  ASSERT_TRUE(call(go_home));
  ASSERT_TRUE(wait([&] { return phase == "home_queued"; }));
  pose.pose.pose = paths.back().poses.back().pose;
  for (size_t i = 1; i <= 3; ++i) {
    ASSERT_TRUE(wait([&] { return ids.size() == i + 1; }));
    EXPECT_EQ(modes.at(i), int(i - 1));
    reply(i, 0.);
  }
  ASSERT_TRUE(wait([&] { return ids.size() == 5 || phase == "no_path"; }));
  ASSERT_EQ(ids.size(), 5u);
  EXPECT_EQ(modes.back(), 0);
  EXPECT_EQ(overrides, 1);
  EXPECT_EQ(stops, 0);
  reply(4, -6.);
  ASSERT_TRUE(wait([&] { return paths.size() == 3 && phase == "tracking_home"; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return ids.size() == 6; }));
  reply(5, 0., Plan::Response::K_MANUAL_CUSTOM_PATH);
  ASSERT_TRUE(wait([&] { return phase == "tree_finished"; }));
  spin(100ms);
  EXPECT_EQ(ids.size(), 6u);
  EXPECT_EQ(overrides, 1);
}

TEST_F(GroundMode, EmptyManualReplyEndsAutomaticPlanningAtTheThirdBound) {
  ASSERT_TRUE(call(init));
  ASSERT_TRUE(wait([&] { return paths.size() == 1; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  ASSERT_TRUE(call(automatic));
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(wait([&] { return ids.size() == i + 1; }));
    EXPECT_EQ(modes.at(i), int(i));
    reply(i, 0., i == 2 ? Plan::Response::K_MANUAL_CUSTOM_PATH : Plan::Response::K_FORWARD);
  }
  ASSERT_TRUE(wait([&] { return phase == "tree_finished"; }));
  spin(100ms);
  EXPECT_EQ(ids.size(), 3u);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(overrides, 0);
}

TEST_F(Control, AutomaticFlightKeepsTheTreeActiveAfterThreeEmptyBounds) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(wait([&] { return ids.size() == i + 1; }));
    EXPECT_EQ(modes.at(i), static_cast<int>(i));
    reply(i, 0.);
  }
  ASSERT_TRUE(wait([&] { return ids.size() == 4 || phase == "no_path"; }));
  ASSERT_EQ(ids.size(), 4u);
  EXPECT_EQ(modes.back(), Plan::Request::K_EXTENDED_BOUND);
  EXPECT_EQ(stops, 0);
  EXPECT_EQ(paths.size(), 1u);  // No movement from the empty replies.
  reply(3, 2.);
  ASSERT_TRUE(wait([&] { return paths.size() == 2 && phase == "tracking"; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return ids.size() == 5; }));
  reply(4, 0., Plan::Response::K_MANUAL_CUSTOM_PATH);
  ASSERT_TRUE(wait([&] { return phase == "tree_finished"; }));
  spin(80ms);
  EXPECT_EQ(ids.size(), 5u);
}

TEST_F(Control, InitializationAndBoundedRetry) {
  EXPECT_FALSE(call(single));
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(single));
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(wait([&] { return ids.size() > i; }));
    EXPECT_EQ(modes[i], static_cast<int>(i));
    reply(i, 0);
  }
  ASSERT_TRUE(wait([&] { return phase == "no_path"; }));
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(ids.size(), 3u);
}

TEST_F(Control, BlockedHomingStopsUntilExplicitRestart) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  for (size_t mission = 0; mission < 2; ++mission) {
    ASSERT_TRUE(call(go_home));
    for (size_t attempt = 0; attempt < 3; ++attempt) {
      const size_t i = 3 * mission + attempt;
      ASSERT_TRUE(wait([&] { return ids.size() > i; }));
      EXPECT_EQ(modes.at(i), static_cast<int>(attempt));
      reply(i, 0);
    }
    ASSERT_TRUE(wait([&] { return phase == "no_path" && stops == static_cast<int>(mission + 1); }));
    spin(100ms);
    EXPECT_EQ(ids.size(), 3 * (mission + 1));
    EXPECT_EQ(overrides, static_cast<int>(mission + 1));
    EXPECT_EQ(paths.size(), 1u);  // Initialization only.
  }
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 7; }));
  EXPECT_EQ(modes.back(), Plan::Request::K_EXTENDED_BOUND);
  reply(6, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2 && phase == "tracking"; }));
}

TEST_F(Control, RejectsUnknownStatusWithoutAPath) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 0, 6);
  ASSERT_TRUE(wait([&] { return phase == "invalid_reply" && stops == 1; }));
  spin(100ms);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(ids.size(), 1u);
  EXPECT_EQ(stops, 1);
}

TEST_F(Control, RejectsPathWithUnknownStatus) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2, 6);
  ASSERT_TRUE(wait([&] { return phase == "invalid_reply" && stops == 1; }));
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(ids.size(), 1u);
}

TEST_F(Control, StaleBoundCannotFinishHoming) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(go_home));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 0);
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  ASSERT_EQ(modes.back(), Plan::Request::K_RELAXED_BOUND);
  Plan::Response stale;
  stale.planning_bound_mode = Plan::Request::K_EXTENDED_BOUND;
  stale.status = Plan::Response::K_MANUAL_CUSTOM_PATH;
  planner->send_response(*ids.back(), stale);
  ASSERT_TRUE(wait([&] { return phase == "invalid_reply" && stops == 1; }));
  EXPECT_EQ(ids.size(), 2u);
  EXPECT_EQ(paths.size(), 1u);
}

TEST_F(Control, StopRejectsOutstandingResultDuringNewMission) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  ASSERT_TRUE(call(cancel));
  ASSERT_TRUE(wait([&] { return stops == 1; }));
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  reply(0, 9);
  spin(70ms);
  EXPECT_EQ(paths.size(), 1u);
  reply(1, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  EXPECT_DOUBLE_EQ(paths.back().poses.back().pose.position.x, 2.5);
  ASSERT_TRUE(call(cancel));
  ASSERT_TRUE(wait([&] { return stops == 2; }));
  pose.pose.pose = paths.back().poses.back().pose;
  spin(70ms);
  EXPECT_EQ(ids.size(), 2u);
}

TEST_F(Control, AutomaticWaitsForArrivalThenQueuesHoming) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  pose.pose.pose = paths.back().poses.back().pose;
  pose.pose.pose.orientation.z = 1.0;
  pose.pose.pose.orientation.w = 0.0;
  spin(70ms);
  EXPECT_EQ(ids.size(), 1u);
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  reply(1, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 3; }));
  ASSERT_TRUE(call(go_home));
  spin(70ms);
  EXPECT_EQ(overrides, 0);
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return ids.size() == 3; }));
  EXPECT_EQ(overrides, 1);
  reply(2, -4);
  ASSERT_TRUE(wait([&] { return paths.size() == 4; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return ids.size() == 4; }));
  reply(3, 0, Plan::Response::K_MANUAL_CUSTOM_PATH);
  ASSERT_TRUE(wait([&] { return phase == "tree_finished"; }));
  spin(100ms);
  EXPECT_EQ(ids.size(), 4u);
}

TEST_F(Control, TimeoutDiscardsResult) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return phase == "request_timeout"; }));
  ASSERT_EQ(ids.size(), 1u);
  reply(0, 2);
  spin(100ms);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(stops, 1);
}

TEST_F(Control, InvalidPathAndPreviewNeverExecute) {
  Start::Request request;
  request.not_exe_path = true;
  ASSERT_TRUE(call(custom, request));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return phase == "preview_complete"; }));
  EXPECT_TRUE(paths.empty());
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  reply(1, std::numeric_limits<double>::quiet_NaN());
  ASSERT_TRUE(wait([&] { return phase == "invalid_path"; }));
  EXPECT_EQ(paths.size(), 1u);
}

TEST_F(Control, FrozenClockAndOdometryStopExecution) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  streaming = false;
  ASSERT_TRUE(wait([&] { return phase == "odometry_stale"; }));
  EXPECT_FALSE(call(single));
  EXPECT_EQ(stops, 1);
}

TEST_F(Control, ClockRewindRequiresNewInitialization) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(single));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  simulated = 1000000000;
  ASSERT_TRUE(wait([&] { return phase == "clock_reset"; }));
  reply(0, 2);
  spin(100ms);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_FALSE(call(single));
}
TEST_F(Control, DisabledControllerCannotStartOrResume) {
  enabled = false;
  spin(70ms);
  EXPECT_FALSE(call(init));
  enabled = true;
  spin(70ms);
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  enabled = false;
  ASSERT_TRUE(wait([&] { return phase == "tracker_lost"; }));
  reply(0, 2);
  spin(80ms);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(stops, 1);
}

TEST_F(Control, FailureOfPreviewDoesNotSignalController) {
  Start::Request request;
  request.not_exe_path = true;
  ASSERT_TRUE(call(custom, request));
  ASSERT_TRUE(wait([&] { return phase == "request_timeout"; }));
  EXPECT_TRUE(paths.empty());
  EXPECT_EQ(stops, 0);
}

TEST_F(Control, TrackingHasAnIndependentDeadline) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2);
  ASSERT_TRUE(wait([&] { return phase == "tracking_timeout"; }));
  EXPECT_EQ(stops, 1);
  EXPECT_EQ(ids.size(), 1u);
}

using SetHome = planner_msgs::srv::PlannerSetHomingPos;
using PciHome = planner_msgs::srv::PciSetHomingPos;
using Mode = planner_msgs::srv::PlannerSetPlanningMode;
using Global = planner_msgs::srv::PlannerGlobal;
using PciGlobal = planner_msgs::srv::PciGlobal;
using Waypoint = planner_msgs::srv::PlannerGoToWaypoint;
using Marker = visualization_msgs::msg::Marker;
using Stamped = geometry_msgs::msg::PoseStamped;

TEST_F(Control, BothHomeAliasesWaitForThePlannerDecision) {
  auto typed = peer->create_client<PciHome>("pci_set_homing_pos");
  auto button = peer->create_client<Trigger>("planner_control_interface/std_srvs/set_homing_position_here");
  ASSERT_TRUE(wait([&] { return typed->service_is_ready() && button->service_is_ready(); }));
  EXPECT_FALSE(call(typed));
  int attempts = 0;
  auto backend = peer->create_service<SetHome>("gbplanner/set_homing_pos",
      [&](SetHome::Request::SharedPtr, SetHome::Response::SharedPtr response) {
        response->success = attempts++ == 0;
      });
  ASSERT_TRUE(wait([&] { return node->count_services("gbplanner/set_homing_pos") == 1; }));
  spin(50ms);
  EXPECT_TRUE(call(button));
  EXPECT_FALSE(call(typed));
  EXPECT_EQ(attempts, 2);
  EXPECT_TRUE(paths.empty());
}

TEST_F(Control, LateHomeResponseCannotAnswerAnotherRequest) {
  std::vector<std::shared_ptr<rmw_request_id_t>> pending;
  auto backend = peer->create_service<SetHome>("gbplanner/set_homing_pos",
      [&](std::shared_ptr<rmw_request_id_t> id, SetHome::Request::SharedPtr) { pending.push_back(id); });
  auto typed = peer->create_client<PciHome>("pci_set_homing_pos");
  ASSERT_TRUE(wait([&] { return typed->service_is_ready(); }));
  auto first = typed->async_send_request(std::make_shared<PciHome::Request>());
  ASSERT_TRUE(wait([&] { return pending.size() == 1; }));
  EXPECT_FALSE(call(typed));
  ASSERT_TRUE(wait([&] { return first.wait_for(0s) == std::future_status::ready; }));
  EXPECT_FALSE(first.get()->success);
  auto second = typed->async_send_request(std::make_shared<PciHome::Request>());
  ASSERT_TRUE(wait([&] { return pending.size() == 2; }));
  SetHome::Response response;
  backend->send_response(*pending.front(), response);
  spin(40ms);
  EXPECT_NE(second.wait_for(0s), std::future_status::ready);
  response.success = true;
  backend->send_response(*pending.back(), response);
  ASSERT_TRUE(wait([&] { return second.wait_for(0s) == std::future_status::ready; }));
  EXPECT_TRUE(second.get()->success);
  EXPECT_TRUE(paths.empty());
  EXPECT_EQ(stops, 0);
}

class ManualControl : public Control {
 protected:
  rclcpp::Service<Mode>::SharedPtr mode;
  rclcpp::Service<Global>::SharedPtr global;
  rclcpp::Client<PciGlobal>::SharedPtr run;
  rclcpp::Client<Trigger>::SharedPtr repeat, navigate;
  std::vector<Global::Request> requests;
  std::vector<std::shared_ptr<rmw_request_id_t>> response_ids;
  bool accept_mode = true;
  int switches = 0;

  void SetUp() override {
    Control::SetUp();
    mode = peer->create_service<Mode>("gbplanner/set_planning_trigger_mode",
        [this](Mode::Request::SharedPtr request, Mode::Response::SharedPtr response) {
          EXPECT_EQ(request->planning_mode, Mode::Request::K_MANUAL);
          ++switches;
          response->success = accept_mode;
        });
    global = peer->create_service<Global>("gbplanner/global",
        [this](std::shared_ptr<rmw_request_id_t> id, Global::Request::SharedPtr request) {
          EXPECT_EQ(++planned, switches);
          requests.push_back(*request);
          response_ids.push_back(id);
        });
    run = peer->create_client<PciGlobal>("pci_global");
    repeat = peer->create_client<Trigger>("planner_control_interface/std_srvs/replan_last_specified_frontier");
    navigate = peer->create_client<Trigger>("planner_control_interface/std_srvs/go_to_waypoint");
    ASSERT_TRUE(wait([&] { return run->service_is_ready() && repeat->service_is_ready() &&
                                 navigate->service_is_ready(); }));
  }
  int planned = 0;
  void sendPath(bool empty = false) {
    Global::Response reply;
    if (!empty) {
      reply.path = {pose.pose.pose, pose.pose.pose};
      reply.path.back().position.y += 1.0;
    }
    global->send_response(*response_ids.back(), reply);
  }
};

TEST_F(ManualControl, PreviewAndReplanUseTheOriginalFrontierFields) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  EXPECT_FALSE(call(repeat));
  PciGlobal::Request request;
  request.id = -1;
  EXPECT_FALSE(call(run, request));
  request.id = 37;
  request.vel_max = 0.4;
  EXPECT_FALSE(call(run, request));
  request.vel_max = 0;
  request.ignore_time = request.not_check_frontier = request.not_exe_path = true;
  ASSERT_TRUE(call(run, request));
  ASSERT_TRUE(wait([&] { return requests.size() == 1; }));
  EXPECT_EQ(requests.front().id, 37);
  EXPECT_TRUE(requests.front().ignore_time);
  EXPECT_TRUE(requests.front().not_check_frontier);
  EXPECT_FALSE(call(single));
  sendPath();
  ASSERT_TRUE(wait([&] { return phase == "preview_complete"; }));
  EXPECT_EQ(paths.size(), 1u);
  ASSERT_TRUE(call(repeat));
  ASSERT_TRUE(wait([&] { return requests.size() == 2; }));
  EXPECT_EQ(requests.back().id, 37);
  EXPECT_FALSE(requests.back().ignore_time);
  EXPECT_FALSE(requests.back().not_check_frontier);
  sendPath();
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  EXPECT_TRUE(ids.empty());
  EXPECT_EQ(stops, 0);
}

TEST_F(ManualControl, StopCancelsManualRepliesAndEmptyPathsNeverTriggerTheTree) {
  EXPECT_FALSE(call(run));
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(run));
  ASSERT_TRUE(wait([&] { return requests.size() == 1; }));
  EXPECT_EQ(requests.front().id, 0);
  ASSERT_TRUE(call(cancel));
  sendPath();
  spin(60ms);
  EXPECT_EQ(paths.size(), 1u);
  ASSERT_TRUE(call(run));
  ASSERT_TRUE(wait([&] { return requests.size() == 2; }));
  sendPath(true);
  ASSERT_TRUE(wait([&] { return phase == "no_path"; }));
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(stops, 1);
  EXPECT_TRUE(ids.empty());
}

TEST_F(ManualControl, ModeRejectionPreventsDispatch) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  accept_mode = false;
  ASSERT_TRUE(call(run));
  ASSERT_TRUE(wait([&] { return phase == "manual_mode_rejected"; }));
  EXPECT_TRUE(requests.empty());
  EXPECT_EQ(paths.size(), 1u);
}

TEST_F(ManualControl, GoalIsStagedTransformedAndCheckedBeforeExecution) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  std::vector<Waypoint::Request> goals;
  auto server = peer->create_service<Waypoint>("gbplanner/go_to_waypoint",
      [&](Waypoint::Request::SharedPtr request, Waypoint::Response::SharedPtr response) {
        goals.push_back(*request);
        response->path = {pose.pose.pose, request->waypoint.pose};
      });
  auto rviz = peer->create_publisher<Stamped>("move_base_simple/goal", 1);
  auto external = peer->create_publisher<Stamped>("global_planner/waypoint_request", 1);
  auto tf = peer->create_publisher<tf2_msgs::msg::TFMessage>("tf_static", rclcpp::QoS(1).transient_local());
  std::vector<Marker> markers;
  auto vis = peer->create_subscription<Marker>("gbplanner/go_to_waypoint_pose_visualization", 5,
      [&](const Marker& m) { markers.push_back(m); });
  ASSERT_TRUE(wait([&] { return rviz->get_subscription_count() && external->get_subscription_count() &&
                                 vis->get_publisher_count() && tf->get_subscription_count(); }));
  EXPECT_FALSE(call(navigate));
  Stamped target;
  target.header.frame_id = "world";
  target.pose = pose.pose.pose;
  rviz->publish(target);
  ASSERT_TRUE(wait([&] { return markers.size() == 1; }));
  EXPECT_EQ(markers.back().action, Marker::ADD);
  target.header.frame_id = "missing";
  external->publish(target);
  ASSERT_TRUE(wait([&] { return markers.size() == 2; }));
  EXPECT_EQ(markers.back().action, Marker::DELETE);
  EXPECT_FALSE(call(navigate));
  tf2_msgs::msg::TFMessage frames;
  auto& transform = frames.transforms.emplace_back();
  transform.header.frame_id = "world";
  transform.child_frame_id = "local";
  transform.transform.translation.y = 3.;
  transform.transform.rotation.w = 1.;
  tf->publish(frames);
  spin(80ms);
  target.header.frame_id = "local";
  external->publish(target);
  ASSERT_TRUE(wait([&] { return markers.size() == 3; }));
  EXPECT_EQ(markers.back().header.frame_id, "world");
  EXPECT_DOUBLE_EQ(markers.back().pose.position.z, 2.);
  EXPECT_DOUBLE_EQ(markers.back().pose.position.y, 3.);
  EXPECT_EQ(paths.size(), 1u);
  ASSERT_TRUE(call(navigate));
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  ASSERT_EQ(goals.size(), 1u);
  EXPECT_EQ(switches, 1);
  EXPECT_TRUE(goals.front().check_collision);
  EXPECT_EQ(goals.front().waypoint.header.frame_id, "world");
  EXPECT_DOUBLE_EQ(goals.front().waypoint.pose.position.y, 3.);
  EXPECT_DOUBLE_EQ(paths.back().poses.back().pose.position.z, 1.5);
  EXPECT_TRUE(ids.empty());
}

TEST_F(ManualControl, DirectWaypointAndAbsoluteYawUseOnlyTheTracker) {
  using Direct = planner_msgs::srv::PciToWaypoint;
  auto direct = peer->create_client<Direct>("pci_to_waypoint");
  auto rotate = peer->create_client<Trigger>("pci_rotate_180_trigger");
  ASSERT_TRUE(wait([&] { return direct->service_is_ready() && rotate->service_is_ready(); }));
  EXPECT_FALSE(call(rotate));
  ASSERT_NO_FATAL_FAILURE(initialize());
  auto req = std::make_shared<Direct::Request>();
  req->header.frame_id = "other";
  req->waypoint = pose.pose.pose;
  req->waypoint.position.y = 0.75;
  req->waypoint.orientation.z = std::sin(.5);
  req->waypoint.orientation.w = std::cos(.5);
  auto rejected = direct->async_send_request(req);
  ASSERT_TRUE(wait([&] { return rejected.wait_for(0s) == std::future_status::ready; }));
  EXPECT_EQ(switches, 0);
  req->header.frame_id = "world";
  auto accepted = direct->async_send_request(req);
  ASSERT_TRUE(wait([&] { return accepted.wait_for(0s) == std::future_status::ready && paths.size() == 2; }));
  ASSERT_EQ(paths.back().poses.size(), 2u);
  EXPECT_EQ(paths.back().poses.back().pose, req->waypoint);
  EXPECT_FALSE(call(rotate));
  pose.pose.pose = req->waypoint;
  ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  ASSERT_TRUE(call(rotate));
  ASSERT_TRUE(wait([&] { return paths.size() == 3; }));
  const auto& goal = paths.back().poses.back().pose;
  EXPECT_EQ(goal.position, req->waypoint.position);
  EXPECT_DOUBLE_EQ(goal.orientation.z, 1.);
  EXPECT_DOUBLE_EQ(goal.orientation.w, 0.);
  EXPECT_EQ(switches, 2);
  EXPECT_TRUE(ids.empty());
}

TEST_F(ManualControl, GateRetriesEmptyReplyAndInspectionUsesItsOwnService) {
  using Gate = planner_msgs::srv::PlannerRequestPath;
  int attempts = 0, inspections = 0;
  auto passage = peer->create_service<Gate>("gbplanner/passing_gate",
      [&](Gate::Request::SharedPtr, Gate::Response::SharedPtr res) {
        if (++attempts > 1) {
          res->path = {pose.pose.pose, pose.pose.pose};
          res->path.back().position.x += 1.;
        }
      });
  auto inspect = peer->create_service<Plan>("gbplanner/get_inspection_path",
      [&](Plan::Request::SharedPtr req, Plan::Response::SharedPtr res) {
        ++inspections;
        EXPECT_EQ(req->header.frame_id, "world");
        EXPECT_GT(req->header.stamp.sec, 0);
        EXPECT_EQ(req->bound_mode, 0);
        res->path = {pose.pose.pose, pose.pose.pose};
        res->path.back().position.y += 1.;
      });
  const std::string prefix = "planner_control_interface/std_srvs/";
  auto gate = peer->create_client<Trigger>(prefix + "pass_gate");
  auto view = peer->create_client<Trigger>(prefix + "inspection_srv_trigger");
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(gate));
  ASSERT_TRUE(wait([&] { return phase == "no_path"; }));
  ASSERT_TRUE(call(gate));
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  pose.pose.pose = paths.back().poses.back().pose;
  ASSERT_TRUE(wait([&] { return phase == "ready"; }));
  EXPECT_FALSE(call(gate));
  ASSERT_TRUE(call(view));
  EXPECT_FALSE(call(view));
  ASSERT_TRUE(wait([&] { return paths.size() == 3; }));
  EXPECT_EQ(attempts, 2);
  EXPECT_EQ(switches, 2);
  EXPECT_EQ(inspections, 1);
  EXPECT_TRUE(ids.empty());
}

TEST_F(Control, RectangleForwardingRequiresABackendAndPreservesItsResult) {
  using In = planner_msgs::srv::PciGeofence;
  using Out = planner_msgs::srv::PlannerGeofence;
  auto client = peer->create_client<In>("pci_geofence");
  ASSERT_TRUE(wait([&] { return client->service_is_ready(); }));
  In::Request req;
  req.rectangles.resize(1);
  req.rectangles.front().center.x = 12.3;
  req.rectangles.front().size.y = 3.;
  EXPECT_FALSE(call(client, req));
  int received = 0;
  auto backend = peer->create_service<Out>("gbplanner/geofence",
      [&](Out::Request::SharedPtr in, Out::Response::SharedPtr out) {
        EXPECT_EQ(in->rectangles, req.rectangles);
        out->success = ++received == 1;
      });
  spin(80ms);
  EXPECT_TRUE(call(client, req));
  EXPECT_FALSE(call(client, req));
  EXPECT_EQ(received, 2);
  EXPECT_TRUE(paths.empty());
}

using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;
using GetMarkers = visualization_msgs::srv::GetInteractiveMarkers;
TEST_F(ManualControl, SearchUsesMarkerFeedbackAndHonorsPreviewAndBounds) {
  using In = planner_msgs::srv::PciSearch;
  using Out = planner_msgs::srv::PlannerSearch;
  auto client = peer->create_client<In>("pci_search");
  auto get = peer->create_client<GetMarkers>("waypoints/get_interactive_markers");
  auto feedback = peer->create_publisher<Feedback>("waypoints/feedback", 10);
  std::vector<Out::Request> queries;
  auto backend = peer->create_service<Out>("gbplanner/search",
      [&](Out::Request::SharedPtr req, Out::Response::SharedPtr res) {
        queries.push_back(*req);
        res->success = true;
        res->path = {req->use_current_state ? pose.pose.pose : req->source, req->target};
      });
  ASSERT_TRUE(wait([&] { return client->service_is_ready() && get->service_is_ready() &&
                                  feedback->get_subscription_count(); }));
  auto initial = get->async_send_request(std::make_shared<GetMarkers::Request>());
  ASSERT_TRUE(wait([&] { return initial.wait_for(0s) == std::future_status::ready; }));
  auto markers = initial.get()->markers;
  ASSERT_EQ(markers.size(), 2u);
  for (const auto& m : markers) {
    EXPECT_EQ(m.header.frame_id, "world");
    EXPECT_DOUBLE_EQ(m.pose.position.z, 1.5);
    Feedback event;
    event.header = m.header;
    event.marker_name = m.name;
    event.client_id = "test";
    event.event_type = Feedback::POSE_UPDATE;
    event.pose = m.pose;
    event.pose.position.x = m.name == "wp_source" ? 3. : 4.;
    feedback->publish(event);
    spin(40ms);
  }
  In::Request req;
  req.not_exe_path = true;
  req.bound_mode = In::Request::K_NO_BOUND;
  EXPECT_FALSE(call(client, req));
  req.bound_mode = In::Request::K_RELAXED_BOUND;
  ASSERT_TRUE(call(client, req));
  ASSERT_TRUE(wait([&] { return phase == "preview_complete"; }));
  ASSERT_EQ(queries.size(), 1u);
  EXPECT_FALSE(queries.front().use_current_state);
  EXPECT_EQ(queries.front().bound_mode, req.bound_mode);
  EXPECT_EQ(queries.front().header.frame_id, "world");
  EXPECT_GT(queries.front().header.stamp.sec, 0);
  EXPECT_DOUBLE_EQ(queries.front().source.position.x, 3.);
  EXPECT_DOUBLE_EQ(queries.front().target.position.x, 4.);
  EXPECT_TRUE(paths.empty());
  ASSERT_NO_FATAL_FAILURE(initialize());
  req.not_exe_path = false;
  ASSERT_TRUE(call(client, req));
  ASSERT_TRUE(wait([&] { return phase == "invalid_path"; }));
  EXPECT_EQ(paths.size(), 1u);
  req.use_current_state = true;
  ASSERT_TRUE(call(client, req));
  ASSERT_TRUE(wait([&] { return paths.size() == 2; }));
  EXPECT_EQ(switches, 3);
  EXPECT_TRUE(queries.back().use_current_state);
  EXPECT_DOUBLE_EQ(paths.back().poses.back().pose.position.x, 4.);
  EXPECT_TRUE(ids.empty());
}

TEST_F(Control, SemanticMenuPublishesOnlyOnAcceptAndFollowsRobotAfterFiveMeters) {
  using Point = planner_semantic_msgs::msg::SemanticPoint;
  auto get = peer->create_client<GetMarkers>("semantics/get_interactive_markers");
  auto feedback = peer->create_publisher<Feedback>("semantics/feedback", 5);
  std::vector<Point> received;
  auto sub = peer->create_subscription<Point>("semantic_location", 5,
      [&](const Point& msg) { received.push_back(msg); });
  ASSERT_TRUE(wait([&] { return get->service_is_ready() && feedback->get_subscription_count() &&
                                sub->get_publisher_count(); }));
  auto initial = get->async_send_request(std::make_shared<GetMarkers::Request>());
  ASSERT_TRUE(wait([&] { return initial.wait_for(0s) == std::future_status::ready; }));
  auto markers = initial.get()->markers;
  ASSERT_EQ(markers.size(), 1u);
  const auto& m = markers.front();
  ASSERT_EQ(m.name, "semantic");
  ASSERT_EQ(m.menu_entries.size(), 4u);
  auto select = [&](const std::string& title) {
    Feedback event;
    event.header = m.header;
    event.marker_name = m.name;
    event.client_id = "test";
    event.event_type = Feedback::MENU_SELECT;
    for (const auto& entry : m.menu_entries) {
      if (entry.title.find(title) != std::string::npos) event.menu_entry_id = entry.id;
    }
    ASSERT_NE(event.menu_entry_id, 0u);
    feedback->publish(event);
    spin(60ms);
  };
  select("Stairs");
  EXPECT_TRUE(received.empty());
  select("Accept");
  ASSERT_EQ(received.size(), 1u);
  EXPECT_FLOAT_EQ(received.front().point.x, 1.5f);
  EXPECT_EQ(received.front().type.value, Point::_type_type::K_STAIRCASE);
  pose.pose.pose.position.x = 6.;
  spin(60ms);
  select("Door");
  ASSERT_EQ(received.size(), 1u);
  select("Accept");
  ASSERT_EQ(received.size(), 2u);
  EXPECT_EQ(received.back().header.frame_id, "world");
  EXPECT_FLOAT_EQ(received.back().point.x, 6.f);
  EXPECT_EQ(received.back().type.value, Point::_type_type::K_DOOR);
  EXPECT_TRUE(paths.empty());
}
}  // namespace
