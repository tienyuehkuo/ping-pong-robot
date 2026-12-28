#include "flight_estimator/flight_estimator_node.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#include <rclcpp_components/register_node_macro.hpp>

namespace flight_estimator
{

namespace
{
constexpr double kPathStepS = 0.01;
constexpr int kLongestPath = 200;  // steps

/// A setting that has no sensible default. It is read once, so later changes are refused.
template<typename T>
T required(rclcpp::Node & node, const std::string & name)
{
  rcl_interfaces::msg::ParameterDescriptor fixed_after_start;
  fixed_after_start.read_only = true;
  try {
    return node.declare_parameter<T>(name, fixed_after_start);
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
    throw std::invalid_argument("the setting '" + name + "' is missing");
  }
}

ball_physics::PathPrediction read_physics(rclcpp::Node & node)
{
  const ball_physics::FlightModel flight(
    {.drag = required<double>(node, "air.drag"), .curve = required<double>(node, "air.curve")});
  const ball_physics::ContactModel table(
    {.bounciness = required<double>(node, "table.bounciness"),
      .friction = required<double>(node, "table.friction")});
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

/// Where the ball goes from here, until it is below the tabletop.
std::vector<geometry_msgs::msg::Point> path_ahead(
  const ball_physics::PathPrediction & path, ball_physics::Ball ball)
{
  std::vector<geometry_msgs::msg::Point> points;
  while (ball.position.z() >= 0 && points.size() <= kLongestPath) {
    points.push_back(to_message<geometry_msgs::msg::Point>(ball.position));
    ball = path.after(ball, kPathStepS);
  }
  return points;
}
}  // namespace

FlightEstimatorNode::FlightEstimatorNode(const rclcpp::NodeOptions & options)
: Node("flight_estimator", options),
  path_(read_physics(*this)),
  tracker_(path_, required<double>(*this, "camera_error"))
{
  // Like the pictures, no sight line is ever skipped to catch up.
  const auto keep_all = rclcpp::QoS(rclcpp::KeepAll()).reliable();
  publisher_ = create_publisher<Flight>("flight", keep_all);
  for (const auto & camera : required<std::vector<std::string>>(*this, "cameras")) {
    subscriptions_.push_back(
      create_subscription<SightLine>(
        camera + "/sight_line", keep_all,
        [this](const SightLine & message) {on_sight_line(message);}));
  }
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
    const auto ball = path_.after(flight->ball, newest_->seconds() - flight->time_s);
    answer.known = true;
    answer.position = to_message<geometry_msgs::msg::Point>(ball.position);
    answer.velocity = to_message<geometry_msgs::msg::Vector3>(ball.velocity);
    answer.spin = to_message<geometry_msgs::msg::Vector3>(ball.spin);
    answer.path = path_ahead(path_, ball);
  }
  publisher_->publish(answer);
}

}  // namespace flight_estimator

RCLCPP_COMPONENTS_REGISTER_NODE(flight_estimator::FlightEstimatorNode)
