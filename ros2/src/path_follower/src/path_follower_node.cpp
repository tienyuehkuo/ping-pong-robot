#include "path_follower/path_follower_node.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/quaternion.hpp>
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

double read_not_negative(rclcpp::Node & node, const std::string & name)
{
  const double value = node_tools::required<double>(node, name);
  if (!(value >= 0) || !std::isfinite(value)) {
    throw std::invalid_argument("'" + name + "' must not be negative");
  }
  return value;
}

Eigen::Quaterniond to_turn(const geometry_msgs::msg::Quaternion & message)
{
  return Eigen::Quaterniond(message.w, message.x, message.y, message.z).normalized();
}

Path to_path(const trajectory_msgs::msg::MultiDOFJointTrajectory & message)
{
  if (message.header.frame_id != kFrame) {
    throw std::invalid_argument("it is not in the frame 'table'");
  }
  const rclcpp::Time start(message.header.stamp);
  std::vector<PathPoint> points;
  points.reserve(message.points.size());
  for (const auto & point : message.points) {
    if (point.transforms.size() != 1 || point.velocities.size() != 1) {
      throw std::invalid_argument("every point needs one place and one velocity");
    }
    const auto & pose = point.transforms.front();
    const auto & velocity = point.velocities.front();
    points.push_back(
      {(start + rclcpp::Duration(point.time_from_start)).seconds(),
        {to_vector(pose.translation), to_turn(pose.rotation)},
        {to_vector(velocity.linear), to_vector(velocity.angular)}});
  }
  return Path(std::move(points));
}
}  // namespace

PathFollowerNode::PathFollowerNode(const rclcpp::NodeOptions & options)
: Node("path_follower", options),
  settings_{read_not_negative(*this, "arm_delay_s"), read_not_negative(*this, "correction_per_s")}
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
    paths_.add(to_path(message));
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "Ignored a path: %s", error.what());
  }
}

void PathFollowerNode::hear_racket(const RacketState & message)
{
  if (paths_.empty()) {
    return;
  }
  const double measured_at_s = rclcpp::Time(message.header.stamp).seconds();
  const Pose measured{to_vector(message.pose.position), to_turn(message.pose.orientation)};
  paths_.forget_before(measured_at_s);
  const Velocity velocity = velocity_to_follow(paths_, measured, measured_at_s, settings_);

  TwistStamped answer;
  answer.header = message.header;
  answer.twist.linear = to_message<Vector3>(velocity.linear);
  answer.twist.angular = to_message<Vector3>(velocity.angular);
  publisher_->publish(answer);
}

}  // namespace path_follower

RCLCPP_COMPONENTS_REGISTER_NODE(path_follower::PathFollowerNode)
