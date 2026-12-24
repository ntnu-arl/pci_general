#include "pci_general/pci_general.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace explorer {
namespace {
double yaw(const Pose& pose) {
  const auto& q = pose.orientation;
  return std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
}
}  // namespace

PCIGeneral::PCIGeneral(const rclcpp::Node::SharedPtr& node) : node_(node) {
  if (!node_->get_parameter("use_sim_time").as_bool()) {
    throw std::invalid_argument("The Harmonic path adapter requires use_sim_time");
  }
  ground_robot_ = node_->declare_parameter("ground_robot", std::string());
  const bool ground = !ground_robot_.empty();
  if (ground && ground_robot_ != "smb" && ground_robot_ != "scout_mini" && ground_robot_ != "b2")
    throw std::invalid_argument("Unknown Harmonic ground vehicle");
  // Initialization offsets from docker/main. The controller owns velocity limits.
  takeoff_ = node_->declare_parameter("init_motion.z_takeoff", 1.7);
  drop_ = node_->declare_parameter("init_motion.z_drop", 0.2);
  forward_ = node_->declare_parameter("init_motion.x_forward", 0.5);
  goal_tolerance_ = node_->declare_parameter("goal_tolerance", 0.3);
  yaw_tolerance_ = node_->declare_parameter("goal_yaw_tolerance", 0.35);
  if (!std::isfinite(takeoff_ + drop_ + forward_ + goal_tolerance_ + yaw_tolerance_) ||
      (ground ? (takeoff_ != 0 || drop_ != 0 || forward_ <= 0) :
                (takeoff_ <= 0 || drop_ < 0 || drop_ >= takeoff_ || forward_ < 0)) ||
      goal_tolerance_ <= 0 || yaw_tolerance_ <= 0) {
    throw std::invalid_argument("Invalid initialization offsets or tracker tolerances");
  }
  if (node_->declare_parameter("camera_pitch_control", false)) {
    pitch_tolerance_ = node_->declare_parameter("path_progression_pitch_thr", 0.2);
    if (!std::isfinite(pitch_tolerance_) || pitch_tolerance_ <= 0.)
      throw std::invalid_argument("Invalid camera pitch tolerance");
    camera_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "cam_pitch", rclcpp::SensorDataQoS().keep_last(1),
        [this](const sensor_msgs::msg::JointState& state) {
          const auto joint = std::find(state.name.begin(), state.name.end(), "camera_joint_pitch");
          if (joint == state.name.end()) return;
          const auto index = static_cast<size_t>(joint - state.name.begin());
          if (index >= state.position.size() || !std::isfinite(state.position[index])) return;
          camera_pitch_ = state.position[index];
          camera_time_ = std::chrono::steady_clock::now();
        });
  }
  if (ground) {
    if (ground_robot_ == "b2") {
      walking_ = node_->create_subscription<std_msgs::msg::String>(
          "/b2/simulation/walking_state", 1, [this](const std_msgs::msg::String& state) {
            upright_ = state.data == "standing" || state.data == "walking";
            walking_time_ = std::chrono::steady_clock::now();
          });
    }
    // Require the planner to acknowledge a newly decoded, correctly framed grid.
    terrain_ = node_->create_subscription<std_msgs::msg::Header>(
        "integrated_elevation", 1, [this](const std_msgs::msg::Header& h) {
          if (h.frame_id != (walking_ ? "odom" : ground_robot_ + "/odom") || h.stamp.sec < 0 ||
              h.stamp.nanosec >= 1000000000u) return;
          const int64_t stamp = rclcpp::Time(h.stamp).nanoseconds();
          const int64_t now = node_->now().nanoseconds();
          if (stamp <= 0 || std::abs(now - stamp) > 1500000000LL ||
              (stamp <= terrain_stamp_ && now >= terrain_stamp_)) return;
          terrain_stamp_ = stamp;
          heartbeat_ = std::chrono::steady_clock::now();
        });
  } else {
    readiness_ = node_->create_subscription<std_msgs::msg::Bool>(
        "controller/ready", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool& message) {
          path_mode_ = message.data;
          heartbeat_ = std::chrono::steady_clock::now();
        });
  }
  path_ = node_->create_publisher<nav_msgs::msg::Path>("gbplanner_path", 1);
  homing_ = node_->create_publisher<std_msgs::msg::Bool>("gbplanner_is_homing", 1);
}

bool PCIGeneral::ready() const {
  if (terrain_) {
    if (walking_ && (!upright_ || walking_->get_publisher_count() != 1 ||
        std::chrono::steady_clock::now() - walking_time_ >= std::chrono::milliseconds(1500))) return false;
    if (!node_->get_clock()->ros_time_is_active() || terrain_stamp_ <= 0 ||
        terrain_->get_publisher_count() != 1 ||
        std::abs(node_->now().nanoseconds() - terrain_stamp_) > 1500000000LL ||
        std::chrono::steady_clock::now() - heartbeat_ >= std::chrono::milliseconds(1500)) return false;
    // RViz and test probes can also subscribe to a route. Check the actual tracker.
    const auto tracked = [this](const std::string& topic) {
      auto endpoints = node_->get_subscriptions_info_by_topic(topic);
      return std::count_if(endpoints.begin(), endpoints.end(), [this](const auto& endpoint) {
        return endpoint.node_namespace() == (walking_ ? "/" : "/" + ground_robot_) &&
               endpoint.node_name() == ground_robot_ + "_path_tracker";
      }) == 1;
    };
    return tracked(path_->get_topic_name()) && tracked("/" + ground_robot_ + "/stop_path");
  }
  // The upstream controller announces autonomous path mode every 500 ms.
  if (camera_ && (camera_time_ == std::chrono::steady_clock::time_point{} ||
      camera_->get_publisher_count() != 1 ||
      std::chrono::steady_clock::now() - camera_time_ >= std::chrono::milliseconds(1500))) return false;
  return node_->get_clock()->ros_time_is_active() && path_mode_ &&
      readiness_->get_publisher_count() == 1 && path_->get_subscription_count() > 0 &&
      std::chrono::steady_clock::now() - heartbeat_ < std::chrono::milliseconds(1500);
}

Path PCIGeneral::initialization(const Pose& start) const {
  Path path{start};
  Pose target = start;
  if (terrain_) {
    target.position.x += forward_;
    return {start, target};
  }
  target.position.z += takeoff_;
  path.push_back(target);
  target.position.z -= drop_;
  path.push_back(target);
  target.position.x += forward_;
  path.push_back(target);
  return path;
}

void PCIGeneral::execute(const Path& path, bool homing) {
  nav_msgs::msg::Path message;
  message.header.frame_id = node_->get_parameter("world_frame").as_string();
  message.header.stamp = node_->now();
  message.poses.reserve(path.size());
  for (const auto& pose : path) {
    geometry_msgs::msg::PoseStamped point;
    point.header = message.header;
    point.pose = pose;
    message.poses.push_back(point);
  }
  std_msgs::msg::Bool flag;
  flag.data = homing;
  homing_->publish(flag);
  path_->publish(message);
}

bool PCIGeneral::reached(const Pose& pose, const Pose& goal) const {
  const auto& p = pose.position;
  const auto& g = goal.position;
  if (camera_) {
    const auto& q = goal.orientation;
    const double target = std::asin(std::clamp(2 * (q.w*q.y - q.z*q.x), -1., 1.));
    if (std::abs(std::remainder(target - camera_pitch_, 2 * std::acos(-1.))) > pitch_tolerance_)
      return false;
  }
  const double error = yaw(goal) - yaw(pose);
  return std::hypot(p.x - g.x, p.y - g.y, p.z - g.z) <= goal_tolerance_ &&
      std::abs(std::atan2(std::sin(error), std::cos(error))) <= yaw_tolerance_;
}
}  // namespace explorer
