#include "flight_estimator/flight_estimator_node.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp_components/register_node_macro.hpp>

namespace flight_estimator
{

namespace
{
constexpr double kPathStepS = 0.01;
constexpr int kLongestPath = 200;  // steps

/// A setting that has no sensible default. It is read once, so later changes are refused.
double required(rclcpp::Node & node, const std::string & name)
{
  rcl_interfaces::msg::ParameterDescriptor fixed_after_start;
  fixed_after_start.read_only = true;
  try {
    return node.declare_parameter<double>(name, fixed_after_start);
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
    throw std::invalid_argument("the setting '" + name + "' is missing");
  }
}

ball_physics::PathPrediction read_physics(rclcpp::Node & node)
{
  const ball_physics::FlightModel flight(
    {.drag = required(node, "air.drag"), .curve = required(node, "air.curve")});
  const ball_physics::ContactModel table(
    {.bounciness = required(node, "table.bounciness"),
      .friction = required(node, "table.friction")});
  return {flight, table};
}

template<typename Message>
Message to_message(const Eigen::Vector3d & vector)
{
  Message message;
  message.x = vector.x();
  message.y = vector.y();
  message.z = vector.z();
  return message;
}
}  // namespace

FlightEstimatorNode::FlightEstimatorNode(const rclcpp::NodeOptions & options)
: Node("flight_estimator", options),
  path_(read_physics(*this)),
  tracker_(path_, required(*this, "camera_error")),
  floor_height_(required(*this, "floor_height"))
{
  if (!std::isfinite(floor_height_)) {
    throw std::invalid_argument("the setting 'floor_height' must be finite");
  }
  // Like the pictures, no sight line is ever skipped to catch up.
  const auto keep_all = rclcpp::QoS(rclcpp::KeepAll()).reliable();
  publisher_ = create_publisher<Flight>("flight", keep_all);
  subscription_ = create_subscription<SightLine>(
    "sight_lines", keep_all, [this](const SightLine & message) {on_sight_line(message);});
}

void FlightEstimatorNode::on_sight_line(const SightLine & message)
{
  if (message.status != SightLine::FOUND) {
    return;
  }
  const rclcpp::Time time(message.header.stamp);
  newest_ = newest_ ? std::max(*newest_, time) : time;
  tracker_.add(
    {time.seconds(), {message.origin.x, message.origin.y, message.origin.z},
      {message.direction.x, message.direction.y, message.direction.z}});

  Flight answer;
  answer.header.stamp = *newest_;
  answer.header.frame_id = "table";
  if (const auto flight = tracker_.flight()) {
    const auto [ball, bounces] =
      path_.travel(flight->ball, newest_->seconds() - flight->time_s);
    answer.path = path_ahead(ball);
    // A flight ends at the floor. After a pause between two balls, this one is long over.
    answer.known = !answer.path.empty();
    answer.position = to_message<geometry_msgs::msg::Point>(ball.position);
    answer.velocity = to_message<geometry_msgs::msg::Vector3>(ball.velocity);
    answer.spin = to_message<geometry_msgs::msg::Vector3>(ball.spin);
    answer.bounces_on_our_side = bounces;
  }
  publisher_->publish(answer);
}

/// Where the ball goes from here until it touches the floor.
std::vector<geometry_msgs::msg::Point> FlightEstimatorNode::path_ahead(
  ball_physics::Ball ball) const
{
  std::vector<geometry_msgs::msg::Point> points;
  while (ball.position.z() >= floor_height_ + ball_physics::kBallRadius &&
    points.size() <= kLongestPath)
  {
    points.push_back(to_message<geometry_msgs::msg::Point>(ball.position));
    ball = path_.after(ball, kPathStepS);
  }
  return points;
}

}  // namespace flight_estimator

RCLCPP_COMPONENTS_REGISTER_NODE(flight_estimator::FlightEstimatorNode)
