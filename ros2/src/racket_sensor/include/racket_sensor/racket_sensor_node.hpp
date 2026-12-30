#pragma once

#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <ping_pong_interfaces/msg/racket_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include "racket_sensor/arm_shape.hpp"

namespace racket_sensor
{

/// Turns every measurement of the arm's joints into the state of its racket, so that no other node
/// needs to know the arm.
class RacketSensorNode : public rclcpp::Node
{
public:
  explicit RacketSensorNode(const rclcpp::NodeOptions & options);

private:
  using Description = std_msgs::msg::String;
  using JointState = sensor_msgs::msg::JointState;
  using RacketStateMessage = ping_pong_interfaces::msg::RacketState;

  void learn_arm(const Description & message);
  void hear_joints(const JointState & message);

  std::string base_frame_;
  std::string racket_frame_;
  std::optional<ArmShape> arm_;
  rclcpp::Publisher<RacketStateMessage>::SharedPtr publisher_;
  rclcpp::Subscription<Description>::SharedPtr description_subscription_;
  rclcpp::Subscription<JointState>::SharedPtr joints_subscription_;
};

}  // namespace racket_sensor
