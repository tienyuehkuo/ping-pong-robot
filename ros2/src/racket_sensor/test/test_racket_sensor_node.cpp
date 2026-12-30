#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "racket_sensor/racket_sensor_node.hpp"
#include "two_joint_arm.hpp"

using ping_pong_interfaces::msg::RacketState;
using racket_sensor::RacketSensorNode;
using sensor_msgs::msg::JointState;
using namespace std::chrono_literals;

namespace
{

/// Tests of other packages run at the same time and use the same topics.
constexpr char kOwnTopics[] = "__ns:=/racket_sensor_test";

class RacketSensorNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    description_ = helper_->create_publisher<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local());
    joints_ = helper_->create_publisher<JointState>("joint_states", 1);
    listener_ = helper_->create_subscription<RacketState>(
      "racket_state", 1, [this](const RacketState & message) {heard_ = message;});
    executor_.add_node(helper_);
    executor_.add_node(sensor_);
  }

  void describe_arm()
  {
    std_msgs::msg::String message;
    message.data = kTwoJointArm;
    description_->publish(message);
  }

  /// Reports the outstretched arm, turning at 1 rad/s, until an answer comes or the time is up.
  std::optional<RacketState> answer(const std::vector<std::string> & joints, auto patience)
  {
    JointState state;
    state.header.stamp.sec = 5;
    state.name = joints;
    state.position.resize(joints.size(), 0.);
    state.velocity.resize(joints.size(), 0.);
    state.velocity[0] = 1;
    const auto end = std::chrono::steady_clock::now() + patience;
    while (!heard_ && std::chrono::steady_clock::now() < end) {
      joints_->publish(state);
      executor_.spin_some(20ms);
      rclcpp::sleep_for(5ms);
    }
    return heard_;
  }

  rclcpp::Node::SharedPtr helper_ = std::make_shared<rclcpp::Node>(
    "helper", rclcpp::NodeOptions().arguments({"--ros-args", "-r", kOwnTopics}));
  std::shared_ptr<RacketSensorNode> sensor_ = std::make_shared<RacketSensorNode>(
    rclcpp::NodeOptions().arguments({"--ros-args", "-r", kOwnTopics}).parameter_overrides(
      {{"base_frame", "table"}, {"racket_frame", "racket"}}));
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr description_;
  rclcpp::Publisher<JointState>::SharedPtr joints_;
  rclcpp::Subscription<RacketState>::SharedPtr listener_;
  std::optional<RacketState> heard_;
};

TEST_F(RacketSensorNodeTest, ReportsTheRacketWithTheTimeOfTheMeasurement)
{
  describe_arm();
  const auto racket = answer({"shoulder", "elbow"}, 5s);
  ASSERT_TRUE(racket);
  EXPECT_EQ(racket->header.frame_id, "table");
  EXPECT_EQ(racket->header.stamp.sec, 5);
  EXPECT_NEAR(racket->pose.position.x, 1.5, 1e-9);
  EXPECT_NEAR(racket->pose.position.z, 1, 1e-9);
  EXPECT_NEAR(racket->pose.orientation.y, -M_SQRT1_2, 1e-9);
  EXPECT_NEAR(racket->pose.orientation.w, M_SQRT1_2, 1e-9);
  EXPECT_NEAR(racket->velocity.linear.y, 1.5, 1e-9);
  EXPECT_NEAR(racket->velocity.angular.z, 1, 1e-9);
}

TEST_F(RacketSensorNodeTest, StaysSilentUntilItKnowsTheArm)
{
  EXPECT_FALSE(answer({"shoulder", "elbow"}, 500ms));
}

TEST_F(RacketSensorNodeTest, StaysSilentIfAJointIsNotMeasured)
{
  describe_arm();
  EXPECT_FALSE(answer({"shoulder"}, 500ms));
}

TEST_F(RacketSensorNodeTest, RefusesToStartWithoutItsSettings)
{
  EXPECT_THROW(RacketSensorNode(rclcpp::NodeOptions()), std::invalid_argument);
}

}  // namespace
