#pragma once

#include <optional>
#include <vector>

#include <ping_pong_interfaces/msg/flight.hpp>
#include <ping_pong_interfaces/msg/sight_line.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ball_physics/path_prediction.hpp"
#include "flight_estimator/flight_tracker.hpp"

namespace flight_estimator
{

/// Connects the flight tracker to ROS topics.
///
/// Listens to the `sight_line` of every camera, and says on `flight` what the ball is doing.
/// Throws while starting if a setting is missing or cannot be right.
class FlightEstimatorNode : public rclcpp::Node
{
public:
  explicit FlightEstimatorNode(const rclcpp::NodeOptions & options);

private:
  using Flight = ping_pong_interfaces::msg::Flight;
  using SightLine = ping_pong_interfaces::msg::SightLine;

  void on_sight_line(const SightLine & message);

  ball_physics::PathPrediction path_;
  FlightTracker tracker_;
  std::optional<rclcpp::Time> newest_;  // The time of the newest sight line.
  rclcpp::Publisher<Flight>::SharedPtr publisher_;
  std::vector<rclcpp::Subscription<SightLine>::SharedPtr> subscriptions_;
};

}  // namespace flight_estimator
