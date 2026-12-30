#pragma once

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <ping_pong_interfaces/msg/racket_state.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include "path_follower/follow.hpp"
#include "path_follower/path.hpp"

namespace path_follower
{

/// Says how fast the racket must move to follow the racket path.
///
/// It knows only the racket and not the arm. It answers every racket state with a velocity. So if
/// the states stop, the velocities stop too, and whoever moves the arm must then stop it.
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

  FollowSettings settings_;
  Paths paths_;
  rclcpp::Publisher<TwistStamped>::SharedPtr publisher_;
  rclcpp::Subscription<Trajectory>::SharedPtr path_subscription_;
  rclcpp::Subscription<RacketState>::SharedPtr racket_subscription_;
};

}  // namespace path_follower
