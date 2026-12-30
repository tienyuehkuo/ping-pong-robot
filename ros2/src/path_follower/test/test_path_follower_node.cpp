#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "path_follower/path_follower_node.hpp"

using geometry_msgs::msg::TwistStamped;
using path_follower::PathFollowerNode;
using ping_pong_interfaces::msg::RacketState;
using trajectory_msgs::msg::MultiDOFJointTrajectory;
using namespace std::chrono_literals;

namespace
{

std::vector<rclcpp::Parameter> settings(double arm_delay_s = 0.02)
{
  return {{"arm_delay_s", arm_delay_s}, {"correction_per_s", 10.}};
}

/// From 4 s on, moves along x at 1 m/s and is at x = 0 at 5 s.
MultiDOFJointTrajectory path_in(const std::string & frame)
{
  MultiDOFJointTrajectory path;
  path.header.frame_id = frame;
  path.header.stamp.sec = 4;
  for (int second = 0; second <= 2; ++second) {
    auto & point = path.points.emplace_back();
    point.time_from_start.sec = second;
    point.transforms.resize(1);
    point.transforms[0].translation.x = second - 1;
    point.velocities.resize(1);
    point.velocities[0].linear.x = 1;
  }
  return path;
}

/// Tests of other packages run at the same time and use the same topics.
constexpr char kOwnTopics[] = "__ns:=/path_follower_test";

class PathFollowerNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    path_ = helper_->create_publisher<MultiDOFJointTrajectory>(
      "racket_path", rclcpp::QoS(1).transient_local());
    racket_ = helper_->create_publisher<RacketState>("racket_state", 1);
    listener_ = helper_->create_subscription<TwistStamped>(
      "racket_velocity", 1, [this](const TwistStamped & message) {heard_ = message;});
    executor_.add_node(helper_);
    executor_.add_node(follower_);
  }

  /// Reports a racket that is 10 cm too high at 5 s, until an answer comes or the time is up.
  std::optional<TwistStamped> answer(auto patience)
  {
    RacketState state;
    state.header.frame_id = "table";
    state.header.stamp.sec = 5;
    state.pose.position.z = 0.1;
    const auto end = std::chrono::steady_clock::now() + patience;
    while (!heard_ && std::chrono::steady_clock::now() < end) {
      racket_->publish(state);
      executor_.spin_some(20ms);
      rclcpp::sleep_for(5ms);
    }
    return heard_;
  }

  rclcpp::Node::SharedPtr helper_ = std::make_shared<rclcpp::Node>(
    "helper", rclcpp::NodeOptions().arguments({"--ros-args", "-r", kOwnTopics}));
  std::shared_ptr<PathFollowerNode> follower_ = std::make_shared<PathFollowerNode>(
    rclcpp::NodeOptions().arguments({"--ros-args", "-r", kOwnTopics})
    .parameter_overrides(settings()));
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<MultiDOFJointTrajectory>::SharedPtr path_;
  rclcpp::Publisher<RacketState>::SharedPtr racket_;
  rclcpp::Subscription<TwistStamped>::SharedPtr listener_;
  std::optional<TwistStamped> heard_;
};

TEST_F(PathFollowerNodeTest, AnswersARacketStateWithThePathsVelocityAndACorrection)
{
  path_->publish(path_in("table"));
  const auto velocity = answer(5s);
  ASSERT_TRUE(velocity);
  EXPECT_EQ(velocity->header.frame_id, "table");
  EXPECT_EQ(velocity->header.stamp.sec, 5);
  EXPECT_NEAR(velocity->twist.linear.x, 1, 1e-9);
  EXPECT_NEAR(velocity->twist.linear.y, 0, 1e-9);
  EXPECT_NEAR(velocity->twist.linear.z, -1, 1e-9);
  EXPECT_NEAR(velocity->twist.angular.x, 0, 1e-9);
}

TEST_F(PathFollowerNodeTest, StaysSilentWithoutAPath)
{
  EXPECT_FALSE(answer(500ms));
}

TEST_F(PathFollowerNodeTest, IgnoresAPathInAnotherFrame)
{
  path_->publish(path_in("floor"));
  EXPECT_FALSE(answer(500ms));
}

TEST_F(PathFollowerNodeTest, RefusesToStartWithoutSensibleSettings)
{
  EXPECT_THROW(PathFollowerNode(rclcpp::NodeOptions()), std::invalid_argument);
  EXPECT_THROW(
    PathFollowerNode(rclcpp::NodeOptions().parameter_overrides(settings(-0.01))),
    std::invalid_argument);
}

}  // namespace
