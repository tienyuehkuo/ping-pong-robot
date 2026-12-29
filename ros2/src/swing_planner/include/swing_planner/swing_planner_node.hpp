#pragma once

#include <ping_pong_interfaces/msg/flight.hpp>
#include <ping_pong_interfaces/msg/swing.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ball_physics/flight_model.hpp"
#include "swing_planner/hit_point.hpp"
#include "swing_planner/shot_planner.hpp"

namespace swing_planner
{

/// Connects the swing planner to ROS topics.
///
/// Listens to `flight`, and says on `swing` how the racket should meet the ball. It plans again
/// for every flight and remembers nothing, so a better estimate always gives a better swing.
/// Throws while starting if a setting is missing or cannot be right.
class SwingPlannerNode : public rclcpp::Node
{
public:
  explicit SwingPlannerNode(const rclcpp::NodeOptions & options);

private:
  using Flight = ping_pong_interfaces::msg::Flight;
  using SwingMessage = ping_pong_interfaces::msg::Swing;

  SwingMessage answer(const Flight & flight) const;
  void describe(const HitPoint & hit, const Shot & shot, SwingMessage & message) const;

  ball_physics::FlightModel flight_;
  HitPointChooser hit_points_;
  ShotPlanner shots_;
  Target target_;
  rclcpp::Publisher<SwingMessage>::SharedPtr publisher_;
  rclcpp::Subscription<Flight>::SharedPtr subscription_;
};

}  // namespace swing_planner
