#include "path_follower/path_follower_node.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "node_tools/settings.hpp"
#include "node_tools/vectors.hpp"

namespace path_follower
{

namespace
{
using geometry_msgs::msg::Vector3;
using node_tools::to_message;
using node_tools::to_vector;

constexpr char kFrame[] = "table";

double read_arm_delay(rclcpp::Node & node)
{
  const double seconds = node_tools::required<double>(node, "arm_delay_s");
  if (!(seconds >= 0) || !std::isfinite(seconds)) {
    throw std::invalid_argument("'arm_delay_s' must not be negative");
  }
  return seconds;
}

Path to_path(const trajectory_msgs::msg::MultiDOFJointTrajectory & message)
{
  if (message.header.frame_id != kFrame) {
    throw std::invalid_argument("it is not in the frame 'table'");
  }
  const rclcpp::Time start(message.header.stamp);
  std::vector<Path::Point> points;
  points.reserve(message.points.size());
  for (const auto & point : message.points) {
    if (point.velocities.size() != 1) {
      throw std::invalid_argument("every point needs one velocity");
    }
    const auto & velocity = point.velocities.front();
    points.push_back(
      {(start + rclcpp::Duration(point.time_from_start)).seconds(),
        {to_vector(velocity.linear), to_vector(velocity.angular)}});
  }
  return Path(std::move(points));
}
}  // namespace

PathFollowerNode::PathFollowerNode(const rclcpp::NodeOptions & options)
: Node("path_follower", options),
  arm_delay_s_(read_arm_delay(*this))
{
  publisher_ = create_publisher<TwistStamped>("racket_velocity", 1);
  // The newest path was perhaps sent before this node started.
  path_subscription_ = create_subscription<Trajectory>(
    "racket_path", rclcpp::QoS(1).reliable().transient_local(),
    [this](const Trajectory & message) {hear_path(message);});
  racket_subscription_ = create_subscription<RacketState>(
    "racket_state", 1, [this](const RacketState & message) {hear_racket(message);});
}

void PathFollowerNode::hear_path(const Trajectory & message)
{
  try {
    path_ = to_path(message);
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "Ignored a path: %s", error.what());
  }
}

void PathFollowerNode::hear_racket(const RacketState & message)
{
  if (!path_) {
    return;
  }
  const double obeyed_at_s = rclcpp::Time(message.header.stamp).seconds() + arm_delay_s_;
  const Velocity velocity = path_->velocity_at(obeyed_at_s);

  TwistStamped answer;
  answer.header = message.header;
  answer.twist.linear = to_message<Vector3>(velocity.linear);
  answer.twist.angular = to_message<Vector3>(velocity.angular);
  publisher_->publish(answer);
}

}  // namespace path_follower

RCLCPP_COMPONENTS_REGISTER_NODE(path_follower::PathFollowerNode)
