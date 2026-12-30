#pragma once

#include <optional>

#include <rclcpp/rclcpp.hpp>

#include <ping_pong_interfaces/msg/hit.hpp>
#include <ping_pong_interfaces/msg/racket_state.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include "racket_path/racket_path_planner.hpp"

namespace racket_path
{

/// Sends the way the racket should go: from where it really is to the newest planned hit, or home.
///
/// It plans again whenever one of the two is updated, from the newest of both. Shortly before a hit, the
/// last way is carried out and no new one is sent.
///
/// The way goes to the hit and on until the racket is home. Its stamp is the time of its first point.
/// For a measured racket, that is the moment of the measurement. Otherwise it lies a little in the
/// future. Until then the older way still holds, and at that moment both agree, so whoever moves the
/// racket can change over without a jump.
///
/// At home, the racket's own axes are those of the table. Its x axis points straight out of the side
/// that hits the ball, and the handle lies along its y axis.
class RacketPathPlannerNode : public rclcpp::Node
{
public:
  explicit RacketPathPlannerNode(const rclcpp::NodeOptions & options);

private:
  using HitMessage = ping_pong_interfaces::msg::Hit;
  using RacketMessage = ping_pong_interfaces::msg::RacketState;
  using Trajectory = trajectory_msgs::msg::MultiDOFJointTrajectory;

  void replan();
  /// The way from this time until the racket is home.
  Trajectory path_from(const rclcpp::Time & start) const;

  RacketPathPlanner planner_;
  rclcpp::Duration start_ahead_;
  std::optional<Hit> hit_;  // The newest, if one is planned.
  std::optional<RacketMessage> racket_;  // The newest, if it was ever measured.
  rclcpp::Publisher<Trajectory>::SharedPtr publisher_;
  rclcpp::Subscription<HitMessage>::SharedPtr hit_subscription_;
  rclcpp::Subscription<RacketMessage>::SharedPtr racket_subscription_;
};

}  // namespace racket_path
