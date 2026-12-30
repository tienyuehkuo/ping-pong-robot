#include "racket_sensor/racket_sensor_node.hpp"

#include <stdexcept>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "node_tools/settings.hpp"
#include "node_tools/vectors.hpp"

namespace racket_sensor
{

using geometry_msgs::msg::Point;
using geometry_msgs::msg::Vector3;
using node_tools::to_message;

RacketSensorNode::RacketSensorNode(const rclcpp::NodeOptions & options)
: Node("racket_sensor", options),
  base_frame_(node_tools::required<std::string>(*this, "base_frame")),
  racket_frame_(node_tools::required<std::string>(*this, "racket_frame"))
{
  // An older state is of no use once there is a newer one.
  const auto newest = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
  publisher_ = create_publisher<RacketStateMessage>("racket_state", newest);
  // The description is sent only once, perhaps before this node started.
  description_subscription_ = create_subscription<Description>(
    "robot_description", rclcpp::QoS(newest).transient_local(),
    [this](const Description & message) {learn_arm(message);});
  joints_subscription_ = create_subscription<JointState>(
    "joint_states", newest, [this](const JointState & message) {hear_joints(message);});
}

void RacketSensorNode::learn_arm(const Description & message)
{
  try {
    arm_.emplace(message.data, base_frame_, racket_frame_);
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "Cannot use this arm: %s", error.what());
  }
}

void RacketSensorNode::hear_joints(const JointState & message)
{
  if (!arm_) {
    return;
  }
  const auto racket = arm_->racket(message.name, message.position, message.velocity);
  if (!racket) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Some of the arm's joints are not measured");
    return;
  }

  RacketStateMessage answer;
  answer.header.stamp = message.header.stamp;
  answer.header.frame_id = base_frame_;
  answer.pose.position = to_message<Point>(racket->place);
  answer.pose.orientation.x = racket->turn.x();
  answer.pose.orientation.y = racket->turn.y();
  answer.pose.orientation.z = racket->turn.z();
  answer.pose.orientation.w = racket->turn.w();
  answer.velocity.linear = to_message<Vector3>(racket->velocity);
  answer.velocity.angular = to_message<Vector3>(racket->angular_velocity);
  publisher_->publish(answer);
}

}  // namespace racket_sensor

RCLCPP_COMPONENTS_REGISTER_NODE(racket_sensor::RacketSensorNode)
