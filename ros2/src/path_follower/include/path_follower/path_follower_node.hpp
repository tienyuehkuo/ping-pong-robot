#pragma once

#include <optional>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <ping_pong_interfaces/msg/racket_state.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include "path_follower/path.hpp"

namespace path_follower
{

/// A part of the arm's side: tells the arm how fast to move its racket.
///
/// That is the velocity that the newest path asks for at the moment when the arm obeys. Nothing is
/// corrected here, because every new path already starts from the real racket.
///
/// It answers every racket state with a velocity. So if the arm is no longer measured, the velocities
/// stop too, and whoever moves the arm must then stop it.
class PathFollowerNode : public rclcpp::Node
{
public:
  explicit PathFollowerNode(const rclcpp::NodeOptions & options);

private:
  using RacketState = ping_pong_interfaces::msg::RacketState;
  using Trajectory = trajectory_msgs::msg::MultiDOFJointTrajectory;
  using TwistStamped = geometry_msgs::msg::TwistStamped;

  void hear_path(const Trajectory & message);
  void hear_racket(const RacketState & message);

  double arm_delay_s_;  // From a measurement to the motion that answers it.
  std::optional<Path> path_;
  rclcpp::Publisher<TwistStamped>::SharedPtr publisher_;
  rclcpp::Subscription<Trajectory>::SharedPtr path_subscription_;
  rclcpp::Subscription<RacketState>::SharedPtr racket_subscription_;
};

}  // namespace path_follower
