#pragma once

#include <ping_pong_interfaces/msg/flight.hpp>
#include <ping_pong_interfaces/msg/hit.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ball_physics/flight_model.hpp"
#include "hit_planner/hit_point.hpp"
#include "hit_planner/shot_planner.hpp"

namespace hit_planner
{

/// Connects the hit planner to ROS topics.
///
/// Listens to `flight`, and says on `hit` how the racket should meet the ball. It plans again
/// for every flight and remembers nothing, so a better estimate always gives a better hit. How the
/// racket gets there is not its concern.
/// Throws while starting if a setting is missing or cannot be right.
class HitPlannerNode : public rclcpp::Node
{
public:
  explicit HitPlannerNode(const rclcpp::NodeOptions & options);

private:
  using Flight = ping_pong_interfaces::msg::Flight;
  using HitMessage = ping_pong_interfaces::msg::Hit;

  HitMessage answer(const Flight & flight) const;
  void describe(const HitPoint & point, const Shot & shot, HitMessage & message) const;

  ball_physics::FlightModel flight_;
  HitPointChooser hit_points_;
  ShotPlanner shots_;
  Target target_;
  rclcpp::Publisher<HitMessage>::SharedPtr publisher_;
  rclcpp::Subscription<Flight>::SharedPtr subscription_;
};

}  // namespace hit_planner
