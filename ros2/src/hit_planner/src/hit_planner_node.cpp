#include "hit_planner/hit_planner_node.hpp"

#include <stdexcept>
#include <utility>
#include <variant>

#include <rclcpp_components/register_node_macro.hpp>

#include "node_tools/settings.hpp"
#include "node_tools/vectors.hpp"

namespace hit_planner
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
  using ping_pong_interfaces::msg::Hit;
  switch (reason) {
    case NoHit::kNeverThere: return Hit::NEVER_THERE;
    case NoHit::kNoBounce: return Hit::NO_BOUNCE;
    case NoHit::kBouncedTwice: return Hit::BOUNCED_TWICE;
    case NoHit::kTooLow: return Hit::TOO_LOW;
  }
  throw std::logic_error("unknown reason for no hit");
}
}  // namespace

HitPlannerNode::HitPlannerNode(const rclcpp::NodeOptions & options)
: Node("hit_planner", options),
  flight_(node_tools::read_flight_model(*this)),
  hit_points_(read_hit_points(*this, flight_)),
  shots_(read_shots(*this, flight_)),
  target_(read_target(*this))
{
  shots_.check(target_);
  // An older flight or hit is of no use once there is a newer one.
  const auto newest = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
  publisher_ = create_publisher<HitMessage>("hit", newest);
  aim_ = create_publisher<TargetMessage>("aim", rclcpp::QoS(newest).transient_local());
  tell_aim();
  flights_ = create_subscription<Flight>(
    "flight", newest, [this](const Flight & flight) {plan(flight);});
  targets_ = create_subscription<TargetMessage>(
    "target", newest, [this](const TargetMessage & message) {aim(message);});
}

void HitPlannerNode::plan(const Flight & flight)
{
  const HitMessage message = answer(flight);
  publisher_->publish(message);
  hit_is_planned_ = message.status == HitMessage::PLANNED;
  take_waiting_target();
}

void HitPlannerNode::aim(const TargetMessage & message)
{
  const Target target{.x = message.x, .y = message.y,
    .flight_time_s = message.flight_time_s, .spin = to_vector(message.spin)};
  try {
    shots_.check(target);
  } catch (const std::invalid_argument & error) {
    RCLCPP_WARN(get_logger(), "kept the old target, because %s", error.what());
    return;
  }
  waiting_target_ = target;
  take_waiting_target();
}

void HitPlannerNode::take_waiting_target()
{
  if (waiting_target_ && !hit_is_planned_) {
    target_ = *std::exchange(waiting_target_, std::nullopt);
    RCLCPP_INFO(get_logger(), "now aiming at (%.2f, %.2f)", target_.x, target_.y);
    tell_aim();
  }
}

void HitPlannerNode::tell_aim() const
{
  TargetMessage message;
  message.x = target_.x;
  message.y = target_.y;
  message.flight_time_s = target_.flight_time_s;
  message.spin = to_message<Vector3>(target_.spin);
  aim_->publish(message);
}

HitPlannerNode::HitMessage HitPlannerNode::answer(const Flight & flight) const
{
  HitMessage message;
  message.header = flight.header;
  if (!flight.known) {
    message.status = HitMessage::NO_FLIGHT;
    return message;
  }
  const ball_physics::Ball ball{
    to_vector(flight.position), to_vector(flight.velocity), to_vector(flight.spin)};
  const auto choice = hit_points_.choose(ball, flight.bounces_on_our_side);
  if (const auto * reason = std::get_if<NoHit>(&choice)) {
    message.status = status_of(*reason);
    return message;
  }
  const auto & point = std::get<HitPoint>(choice);
  const auto shot = shots_.plan(point.ball, target_);
  if (!shot) {
    message.status = HitMessage::NO_SHOT;
    return message;
  }
  message.status = HitMessage::PLANNED;
  describe(point, *shot, message);
  return message;
}

void HitPlannerNode::describe(
  const HitPoint & point, const Shot & shot, HitMessage & message) const
{
  const auto hit_time = rclcpp::Time(message.header.stamp) +
    rclcpp::Duration::from_seconds(point.seconds_ahead);
  message.hit_time = hit_time;
  message.position = to_message<Point>(
    point.ball.position - ball_physics::kBallRadius * shot.hit.facing);
  message.facing = to_message<Vector3>(shot.hit.facing);
  message.velocity = to_message<Vector3>(shot.hit.velocity);

  ball_physics::Ball ball = shot.hit.ball_after;
  for (int step = 0; step * kPathStepS < shot.flight_time_s; ++step) {
    message.return_path.push_back(to_message<Point>(ball.position));
    ball = flight_.after(ball, kPathStepS);
  }
  const auto landing = flight_.after(shot.hit.ball_after, shot.flight_time_s);
  message.return_path.push_back(to_message<Point>(landing.position));
  message.landing_time = hit_time + rclcpp::Duration::from_seconds(shot.flight_time_s);
}

}  // namespace hit_planner

RCLCPP_COMPONENTS_REGISTER_NODE(hit_planner::HitPlannerNode)
