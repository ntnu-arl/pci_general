#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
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
  bool owl_guards = false;
  bool sensing = false;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr integrated;

  void SetUp() override {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"use_sim_time", true}, {"request_timeout", 0.45},
        {"odometry_timeout", 0.25}, {"tracking_timeout", 1.5}});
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

TEST_F(Control, AutomaticHomingStallStopsWithoutRetryOrArrival) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 0, Plan::Response::K_HOMING_STALLED);
  ASSERT_TRUE(wait([&] { return phase == "homing_stalled" && stops == 1; }));
  spin(100ms);
  EXPECT_EQ(paths.size(), 1u);
  EXPECT_EQ(ids.size(), 1u);
  EXPECT_EQ(stops, 1);
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 2; }));
  reply(1, 0, Plan::Response::K_MANUAL_CUSTOM_PATH);
  EXPECT_TRUE(wait([&] { return phase == "tree_finished"; }));
}

TEST_F(Control, RejectsPathOnHomingStall) {
  ASSERT_NO_FATAL_FAILURE(initialize());
  ASSERT_TRUE(call(automatic));
  ASSERT_TRUE(wait([&] { return ids.size() == 1; }));
  reply(0, 2, Plan::Response::K_HOMING_STALLED);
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
}  // namespace
