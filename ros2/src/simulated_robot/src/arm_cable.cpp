// Connects one simulated arm to its robot, like the cable between a real arm and its computer.
//
// All arms live in one Gazebo, and so on one ROS network, each in its own namespace. Every robot has
// a network of its own, where it finds only its own arm.

#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace
{

/// The newest message is kept for whoever starts listening later, as the sender does too.
const rclcpp::QoS kKept = rclcpp::QoS(1).transient_local();

/// Passes on every message, still packed, so that no message type has to be known here.
rclcpp::GenericSubscription::SharedPtr pass_on(
  rclcpp::Node & from, rclcpp::Node & to, const std::string & topic, const std::string & type,
  const rclcpp::QoS & qos)
{
  const auto publisher = to.create_generic_publisher(topic, type, qos);
  return from.create_generic_subscription(
    topic, type, qos,
    [publisher](std::shared_ptr<const rclcpp::SerializedMessage> message) {
      publisher->publish(*message);
    });
}

rclcpp::Context::SharedPtr network(std::size_t domain)
{
  rclcpp::InitOptions options;
  options.set_domain_id(domain);
  // Only the first network handles Ctrl-C and the log.
  options.auto_initialize_logging(false);
  const auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr, options);
  return context;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto arm = std::make_shared<rclcpp::Node>("arm_cable");
  const auto domain = arm->declare_parameter<std::int64_t>("robot_domain");

  const auto robots_network = network(static_cast<std::size_t>(domain));
  const auto robot = std::make_shared<rclcpp::Node>(
    "arm_cable", rclcpp::NodeOptions().context(robots_network).use_global_arguments(false));

  const std::vector<rclcpp::GenericSubscription::SharedPtr> wires{
    pass_on(*arm, *robot, "joint_states", "sensor_msgs/msg/JointState", rclcpp::QoS(1)),
    pass_on(*arm, *robot, "robot_description", "std_msgs/msg/String", kKept),
    pass_on(
      *robot, *arm, "forward_velocity_controller/commands", "std_msgs/msg/Float64MultiArray",
      rclcpp::QoS(1))};

  rclcpp::ExecutorOptions options;
  options.context = robots_network;
  rclcpp::executors::SingleThreadedExecutor listening_to_robot(options);
  listening_to_robot.add_node(robot);
  std::thread to_arm([&listening_to_robot] {listening_to_robot.spin();});

  rclcpp::spin(arm);
  robots_network->shutdown("the simulation has ended");
  to_arm.join();
}
