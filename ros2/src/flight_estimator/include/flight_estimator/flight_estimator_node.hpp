#pragma once

#include <optional>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <ping_pong_interfaces/msg/flight.hpp>
#include <ping_pong_interfaces/msg/sight_line.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ball_physics/path_prediction.hpp"
#include "flight_estimator/flight_tracker.hpp"

namespace flight_estimator
{

/// Connects the flight tracker to ROS topics.
///
/// Listens to the `sight_lines` of all cameras, and says on `flight` what the ball is doing. It
/// does not matter how many cameras there are, or which one saw what.
/// Throws while starting if a setting is missing or cannot be right.
class FlightEstimatorNode : public rclcpp::Node
{
public:
  explicit FlightEstimatorNode(const rclcpp::NodeOptions & options);

private:
  using Flight = ping_pong_interfaces::msg::Flight;
  using SightLine = ping_pong_interfaces::msg::SightLine;

  void on_sight_line(const SightLine & message);
  std::vector<geometry_msgs::msg::Point> path_ahead(ball_physics::Ball ball) const;

  ball_physics::PathPrediction path_;
  FlightTracker tracker_;
  double floor_height_;
  std::optional<rclcpp::Time> newest_;  // The time of the newest sight line.
  rclcpp::Publisher<Flight>::SharedPtr publisher_;
  rclcpp::Subscription<SightLine>::SharedPtr subscription_;
};

}  // namespace flight_estimator
