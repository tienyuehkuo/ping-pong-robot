#include "racket_path/racket_path_planner_node.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "node_tools/settings.hpp"
#include "node_tools/vectors.hpp"

namespace racket_path
{

namespace
{
using geometry_msgs::msg::Vector3;
using node_tools::to_message;
using node_tools::to_vector;
using trajectory_msgs::msg::MultiDOFJointTrajectoryPoint;

constexpr double kPointStepS = 0.01;
// Closer than this, two points could get the same time in a message.
constexpr double kClosestPointsS = 1e-6;

RacketPathPlanner read_planner(rclcpp::Node & node)
{
  const auto home = node_tools::required_numbers(node, "home", 3);
  return {{home[0], home[1], home[2]}, Eigen::Vector3d::UnitX()};
}

rclcpp::Duration read_start_ahead(rclcpp::Node & node)
{
  const double seconds = node_tools::required<double>(node, "start_ahead_s");
  if (!(seconds >= 0) || !std::isfinite(seconds)) {
    throw std::invalid_argument("'start_ahead_s' must not be negative");
  }
  return rclcpp::Duration::from_seconds(seconds);
}

std::optional<Hit> to_hit(const ping_pong_interfaces::msg::Hit & message)
{
  if (message.status != ping_pong_interfaces::msg::Hit::PLANNED) {
    return std::nullopt;
  }
  return Hit{rclcpp::Time(message.hit_time).seconds(), to_vector(message.position),
    to_vector(message.facing), to_vector(message.velocity)};
}

RacketState to_state(const ping_pong_interfaces::msg::RacketState & message)
{
  const auto & turn = message.pose.orientation;
  const Eigen::Quaterniond orientation(turn.w, turn.x, turn.y, turn.z);
  return {
    {to_vector(message.pose.position), to_vector(message.velocity.linear),
      Eigen::Vector3d::Zero()},
    turn_from(orientation, to_vector(message.velocity.angular))};
}

MultiDOFJointTrajectoryPoint to_point(const RacketState & state, double seconds_from_start)
{
  geometry_msgs::msg::Transform pose;
  pose.translation = to_message<Vector3>(state.place.value);
  const Eigen::Quaterniond turn = rotation(state.turn.value);
  pose.rotation.x = turn.x();
  pose.rotation.y = turn.y();
  pose.rotation.z = turn.z();
  pose.rotation.w = turn.w();
  geometry_msgs::msg::Twist velocity;
  velocity.linear = to_message<Vector3>(state.place.velocity);
  velocity.angular = to_message<Vector3>(angular_velocity(state.turn));

  MultiDOFJointTrajectoryPoint point;
  point.transforms.push_back(pose);
  point.velocities.push_back(velocity);
  point.time_from_start = rclcpp::Duration::from_seconds(seconds_from_start);
  return point;
}
}  // namespace

RacketPathPlannerNode::RacketPathPlannerNode(const rclcpp::NodeOptions & options)
: Node("racket_path_planner", options),
  planner_(read_planner(*this)),
  start_ahead_(read_start_ahead(*this))
{
  // An older hit or path is of no use once there is a newer one.
  const auto newest = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
  // Whoever starts later still gets the newest path, and so knows where the racket belongs.
  publisher_ = create_publisher<Trajectory>("racket_path", rclcpp::QoS(newest).transient_local());
  const rclcpp::Time start = now();
  publisher_->publish(path_from(start));
  hit_subscription_ = create_subscription<HitMessage>(
    "hit", newest, [this](const HitMessage & message) {
      hit_ = to_hit(message);
      replan();
    });
  racket_subscription_ = create_subscription<RacketMessage>(
    "racket_state", newest, [this](const RacketMessage & message) {
      racket_ = message;
      replan();
    });
}

void RacketPathPlannerNode::replan()
{
  rclcpp::Time start = now() + start_ahead_;
  std::optional<RacketState> racket;
  if (racket_) {
    start = racket_->header.stamp;
    racket = to_state(*racket_);
  }
  if (planner_.replan(hit_, start.seconds(), racket)) {
    publisher_->publish(path_from(start));
  }
}

RacketPathPlannerNode::Trajectory RacketPathPlannerNode::path_from(
  const rclcpp::Time & start) const
{
  Trajectory path;
  path.header.stamp = start;
  path.header.frame_id = "table";
  path.joint_names = {"racket"};
  const double start_s = start.seconds();
  const double way_s = std::max(0., planner_.home_from_s() - start_s);
  for (int step = 0; step * kPointStepS < way_s - kClosestPointsS; ++step) {
    const double time_s = step * kPointStepS;
    path.points.push_back(to_point(planner_.at(start_s + time_s), time_s));
  }
  path.points.push_back(to_point(planner_.at(start_s + way_s), way_s));
  return path;
}

}  // namespace racket_path

RCLCPP_COMPONENTS_REGISTER_NODE(racket_path::RacketPathPlannerNode)
