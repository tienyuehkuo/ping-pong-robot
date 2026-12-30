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
  publisher_->publish(path_from(now()));
  subscription_ = create_subscription<HitMessage>(
    "hit", newest, [this](const HitMessage & message) {hear(message);});
}

void RacketPathPlannerNode::hear(const HitMessage & message)
{
  std::optional<Hit> hit;
  if (message.status == HitMessage::PLANNED) {
    hit = Hit{rclcpp::Time(message.hit_time).seconds(), to_vector(message.position),
      to_vector(message.facing), to_vector(message.velocity)};
  }
  const rclcpp::Time start = now() + start_ahead_;
  if (planner_.follow(hit, start.seconds())) {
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
  for (int step = 0; step * kPointStepS < way_s; ++step) {
    const double time_s = step * kPointStepS;
    path.points.push_back(to_point(planner_.at(start_s + time_s), time_s));
  }
  path.points.push_back(to_point(planner_.at(start_s + way_s), way_s));
  return path;
}

}  // namespace racket_path

RCLCPP_COMPONENTS_REGISTER_NODE(racket_path::RacketPathPlannerNode)
