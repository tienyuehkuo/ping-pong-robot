#include "swing_planner/swing_planner_node.hpp"

#include <stdexcept>
#include <variant>

#include <rclcpp_components/register_node_macro.hpp>

#include "node_tools/settings.hpp"
#include "node_tools/vectors.hpp"

namespace swing_planner
{

namespace
{
using geometry_msgs::msg::Point;
using geometry_msgs::msg::Vector3;
using node_tools::required;
using node_tools::to_message;
using node_tools::to_vector;

constexpr double kPathStepS = 0.01;

HitPointChooser read_hit_points(
  rclcpp::Node & node, const ball_physics::FlightModel & flight)
{
  const ball_physics::ContactModel table(node_tools::read_material(node, "table"));
  return {{flight, table},
    {.x = required<double>(node, "hit_line.x"),
      .lowest_z = required<double>(node, "hit_line.lowest_z")}};
}

ShotPlanner read_shots(rclcpp::Node & node, const ball_physics::FlightModel & flight)
{
  return {flight, node_tools::read_material(node, "racket"),
    {.clearance = required<double>(node, "net.clearance"),
      .longest_flight_s = required<double>(node, "net.longest_flight_s")}};
}

Target read_target(rclcpp::Node & node)
{
  const auto place = node_tools::required_numbers(node, "target.place", 2);
  const auto spin = node_tools::required_numbers(node, "target.spin", 3);
  return {.x = place[0], .y = place[1],
    .flight_time_s = required<double>(node, "target.flight_time_s"),
    .spin = {spin[0], spin[1], spin[2]}};
}

std::uint8_t status_of(NoHit reason)
{
  using ping_pong_interfaces::msg::Swing;
  switch (reason) {
    case NoHit::kNeverThere: return Swing::NEVER_THERE;
    case NoHit::kNoBounce: return Swing::NO_BOUNCE;
    case NoHit::kBouncedTwice: return Swing::BOUNCED_TWICE;
    case NoHit::kTooLow: return Swing::TOO_LOW;
  }
  throw std::logic_error("unknown reason for no hit");
}
}  // namespace

SwingPlannerNode::SwingPlannerNode(const rclcpp::NodeOptions & options)
: Node("swing_planner", options),
  flight_(node_tools::read_flight_model(*this)),
  hit_points_(read_hit_points(*this, flight_)),
  shots_(read_shots(*this, flight_)),
  target_(read_target(*this))
{
  check(target_);
  // An older flight or swing is of no use once there is a newer one.
  const auto newest = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
  publisher_ = create_publisher<SwingMessage>("swing", newest);
  subscription_ = create_subscription<Flight>(
    "flight", newest, [this](const Flight & flight) {publisher_->publish(answer(flight));});
}

SwingPlannerNode::SwingMessage SwingPlannerNode::answer(const Flight & flight) const
{
  SwingMessage message;
  message.header = flight.header;
  if (!flight.known) {
    message.status = SwingMessage::NO_FLIGHT;
    return message;
  }
  const ball_physics::Ball ball{
    to_vector(flight.position), to_vector(flight.velocity), to_vector(flight.spin)};
  const auto choice = hit_points_.choose(ball, flight.bounces_on_our_side);
  if (const auto * reason = std::get_if<NoHit>(&choice)) {
    message.status = status_of(*reason);
    return message;
  }
  const auto & hit = std::get<HitPoint>(choice);
  const auto shot = shots_.plan(hit.ball, target_);
  if (!shot) {
    message.status = SwingMessage::NO_SHOT;
    return message;
  }
  message.status = SwingMessage::PLANNED;
  describe(hit, *shot, message);
  return message;
}

void SwingPlannerNode::describe(
  const HitPoint & hit, const Shot & shot, SwingMessage & message) const
{
  const auto hit_time = rclcpp::Time(message.header.stamp) +
    rclcpp::Duration::from_seconds(hit.seconds_ahead);
  message.hit_time = hit_time;
  message.position = to_message<Point>(
    hit.ball.position - ball_physics::kBallRadius * shot.swing.facing);
  message.facing = to_message<Vector3>(shot.swing.facing);
  message.velocity = to_message<Vector3>(shot.swing.velocity);

  ball_physics::Ball ball = shot.swing.ball_after;
  for (int step = 0; step * kPathStepS < shot.flight_time_s; ++step) {
    message.return_path.push_back(to_message<Point>(ball.position));
    ball = flight_.after(ball, kPathStepS);
  }
  const auto landing = flight_.after(shot.swing.ball_after, shot.flight_time_s);
  message.return_path.push_back(to_message<Point>(landing.position));
  message.landing_time = hit_time + rclcpp::Duration::from_seconds(shot.flight_time_s);
}

}  // namespace swing_planner

RCLCPP_COMPONENTS_REGISTER_NODE(swing_planner::SwingPlannerNode)
