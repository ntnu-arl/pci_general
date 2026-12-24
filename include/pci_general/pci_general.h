#pragma once

#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <planner_control_interface/planner_control_interface.h>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace explorer {
// Path-only adapter for the guarded controller shipped with the Harmonic simulator.
class PCIGeneral final : public PCIManager {
 public:
  explicit PCIGeneral(const rclcpp::Node::SharedPtr& node);
  bool ready() const override;
  Path initialization(const Pose& pose) const override;
  void execute(const Path& path, bool homing) override;
  bool reached(const Pose& pose, const Pose& goal) const override;

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr homing_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr readiness_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr camera_;
  double camera_pitch_ = 0., pitch_tolerance_ = 0.;
  std::chrono::steady_clock::time_point camera_time_{};
  std::string ground_robot_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr terrain_;
  int64_t terrain_stamp_ = 0;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr walking_;
  std::chrono::steady_clock::time_point walking_time_{};
  bool upright_ = false;
  bool path_mode_ = false;
  std::chrono::steady_clock::time_point heartbeat_;
  double takeoff_, drop_, forward_, goal_tolerance_, yaw_tolerance_;
};
}  // namespace explorer
