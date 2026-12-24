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
  // Owl initialization offsets from docker/main. The controller owns velocity limits.
  takeoff_ = node_->declare_parameter("init_motion.z_takeoff", 1.7);
  drop_ = node_->declare_parameter("init_motion.z_drop", 0.2);
  forward_ = node_->declare_parameter("init_motion.x_forward", 0.5);
  goal_tolerance_ = node_->declare_parameter("goal_tolerance", 0.3);
  yaw_tolerance_ = node_->declare_parameter("goal_yaw_tolerance", 0.35);
  if (!std::isfinite(takeoff_ + drop_ + forward_ + goal_tolerance_ + yaw_tolerance_) ||
      takeoff_ <= 0 || drop_ < 0 || drop_ >= takeoff_ || forward_ < 0 ||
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
  readiness_ = node_->create_subscription<std_msgs::msg::Bool>(
      "controller/ready", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool& message) {
        path_mode_ = message.data;
        heartbeat_ = std::chrono::steady_clock::now();
      });
  path_ = node_->create_publisher<nav_msgs::msg::Path>("gbplanner_path", 1);
  homing_ = node_->create_publisher<std_msgs::msg::Bool>("gbplanner_is_homing", 1);
}

bool PCIGeneral::ready() const {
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
