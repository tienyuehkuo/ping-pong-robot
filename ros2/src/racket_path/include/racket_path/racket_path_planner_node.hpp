#pragma once

#include <rclcpp/rclcpp.hpp>

#include <ping_pong_interfaces/msg/hit.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include "racket_path/racket_path_planner.hpp"

namespace racket_path
{

/// Listens to planned hits and sends the way the racket should go, whenever that changes.
///
/// The way goes to the hit and on until the racket is home. Its stamp is the time of its first
/// point, which lies a little in the future. Until then, the older path still holds, and at that
/// moment both agree. So whoever moves the racket can change over without a jump.
///
/// At home, the racket's own axes are those of the table. Its x axis points straight out of the side
/// that hits the ball, and the handle lies along its y axis.
class RacketPathPlannerNode : public rclcpp::Node
{
public:
  explicit RacketPathPlannerNode(const rclcpp::NodeOptions & options);

private:
  using HitMessage = ping_pong_interfaces::msg::Hit;
  using Trajectory = trajectory_msgs::msg::MultiDOFJointTrajectory;

  void hear(const HitMessage & message);
  /// The way from this time until the racket is home.
  Trajectory path_from(const rclcpp::Time & start) const;

  RacketPathPlanner planner_;
  rclcpp::Duration start_ahead_;
  rclcpp::Publisher<Trajectory>::SharedPtr publisher_;
  rclcpp::Subscription<HitMessage>::SharedPtr subscription_;
};

}  // namespace racket_path
