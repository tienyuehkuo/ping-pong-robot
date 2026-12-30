#pragma once

#include <optional>

#include <ping_pong_interfaces/msg/flight.hpp>
#include <ping_pong_interfaces/msg/hit.hpp>
#include <ping_pong_interfaces/msg/target.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ball_physics/flight_model.hpp"
#include "hit_planner/hit_point.hpp"
#include "hit_planner/shot_planner.hpp"

namespace hit_planner
{

/// Connects the hit planner to ROS topics.
///
/// Listens to `flight`, and says on `hit` how the racket should meet the ball. It plans again
/// for every flight, so a better estimate always gives a better hit. How the racket gets there is
/// not its concern.
///
/// The newest message on `target` says where the ball should go. Until the first one, the settings
/// say it. A new target waits while a hit is planned, because the arm may be swinging already.
/// `aim` always holds the target in use, also for those who start listening later.
/// Throws while starting if a setting is missing or cannot be right.
class HitPlannerNode : public rclcpp::Node
{
public:
  explicit HitPlannerNode(const rclcpp::NodeOptions & options);

private:
  using Flight = ping_pong_interfaces::msg::Flight;
  using HitMessage = ping_pong_interfaces::msg::Hit;
  using TargetMessage = ping_pong_interfaces::msg::Target;

  void plan(const Flight & flight);
  void aim(const TargetMessage & message);
  void take_waiting_target();
  void tell_aim() const;
  HitMessage answer(const Flight & flight) const;
  void describe(const HitPoint & point, const Shot & shot, HitMessage & message) const;

  ball_physics::FlightModel flight_;
  HitPointChooser hit_points_;
  ShotPlanner shots_;
  Target target_;
  std::optional<Target> waiting_target_;
  bool hit_is_planned_ = false;
  rclcpp::Publisher<HitMessage>::SharedPtr publisher_;
  rclcpp::Publisher<TargetMessage>::SharedPtr aim_;
  rclcpp::Subscription<Flight>::SharedPtr flights_;
  rclcpp::Subscription<TargetMessage>::SharedPtr targets_;
};

}  // namespace hit_planner
