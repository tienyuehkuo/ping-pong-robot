#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "racket_path/racket_path_planner_node.hpp"

using ping_pong_interfaces::msg::Hit;
using racket_path::RacketPathPlannerNode;
using trajectory_msgs::msg::MultiDOFJointTrajectory;
using trajectory_msgs::msg::MultiDOFJointTrajectoryPoint;
using Eigen::Vector3d;
using namespace std::chrono_literals;

namespace
{

const Vector3d kHome{-1.5, 0.1, 0.4};
constexpr double kStartAheadS = 0.02;

std::vector<rclcpp::Parameter> settings()
{
  return {{"home", std::vector<double>{-1.5, 0.1, 0.4}}, {"start_ahead_s", kStartAheadS}};
}

Vector3d vector(const auto & message)
{
  return {message.x, message.y, message.z};
}

Vector3d place(const MultiDOFJointTrajectoryPoint & point)
{
  return vector(point.transforms.at(0).translation);
}

Eigen::Quaterniond orientation(const MultiDOFJointTrajectoryPoint & point)
{
  const auto & turn = point.transforms.at(0).rotation;
  return {turn.w, turn.x, turn.y, turn.z};
}

double seconds(const MultiDOFJointTrajectoryPoint & point)
{
  return rclcpp::Duration(point.time_from_start).seconds();
}

Hit hit_at(const rclcpp::Time & hit_time)
{
  Hit hit;
  hit.status = Hit::PLANNED;
  hit.hit_time = hit_time;
  hit.position.x = -0.95;
  hit.position.z = 0.25;
  hit.facing.x = 0.8;
  hit.facing.z = 0.6;
  hit.velocity.x = 1.5;
  hit.velocity.z = 1;
  return hit;
}

class RacketPathPlannerNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<RacketPathPlannerNode>(
      rclcpp::NodeOptions().parameter_overrides(settings()));
    tester_ = std::make_shared<rclcpp::Node>("tester");
    planner_ = tester_->create_publisher<Hit>("hit", rclcpp::QoS(1));
    executor_.add_node(node_);
    executor_.add_node(tester_);
    // It starts listening after the first path was sent.
    subscription_ = tester_->create_subscription<MultiDOFJointTrajectory>(
      "racket_path", rclcpp::QoS(10).transient_local(),
      [this](const MultiDOFJointTrajectory & path) {newest_ = path;});
    spin_until([this] {return planner_->get_subscription_count() && newest_;});
  }

  MultiDOFJointTrajectory answer(const Hit & hit)
  {
    newest_.reset();
    planner_->publish(hit);
    spin_until([this] {return newest_.has_value();});
    return newest_.value();
  }

  bool stays_silent(const Hit & hit)
  {
    newest_.reset();
    planner_->publish(hit);
    spin_until([this] {return newest_.has_value();}, 200ms);
    return !newest_;
  }

  void spin_until(const auto & done, std::chrono::milliseconds limit = 10s)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
    }
  }

  rclcpp::Time in(double seconds)
  {
    return tester_->now() + rclcpp::Duration::from_seconds(seconds);
  }

  std::shared_ptr<rclcpp::Node> node_, tester_;
  rclcpp::Publisher<Hit>::SharedPtr planner_;
  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<MultiDOFJointTrajectory> newest_;
};

TEST_F(RacketPathPlannerNodeTest, SaysAtTheStartThatTheRacketBelongsHome)
{
  ASSERT_TRUE(newest_);
  EXPECT_EQ(newest_->header.frame_id, "table");
  ASSERT_EQ(newest_->points.size(), 1u);
  EXPECT_LT((place(newest_->points[0]) - kHome).norm(), 1e-9);
  EXPECT_NEAR(orientation(newest_->points[0]).w(), 1, 1e-9);
  // Without a hit, that does not change.
  Hit none;
  none.status = Hit::NO_FLIGHT;
  EXPECT_TRUE(stays_silent(none));
}

TEST_F(RacketPathPlannerNodeTest, SendsTheWayToTheHitAndHome)
{
  const rclcpp::Time before = tester_->now();
  const Hit hit = hit_at(in(1));
  const auto path = answer(hit);
  const rclcpp::Time start(path.header.stamp, RCL_ROS_TIME);
  EXPECT_GE((start - before).seconds(), kStartAheadS);
  EXPECT_LE((start - tester_->now()).seconds(), kStartAheadS);
  EXPECT_EQ(path.joint_names, std::vector<std::string>{"racket"});

  EXPECT_LT((place(path.points.front()) - kHome).norm(), 1e-9);
  const double hit_s = (rclcpp::Time(hit.hit_time, RCL_ROS_TIME) - start).seconds();
  EXPECT_NEAR(seconds(path.points.back()), hit_s + 0.5, 1e-5);
  EXPECT_LT((place(path.points.back()) - kHome).norm(), 1e-9);
  EXPECT_LT(vector(path.points.back().velocities.at(0).linear).norm(), 1e-9);

  for (std::size_t i = 1; i < path.points.size(); ++i) {
    const auto & last = path.points[i - 1], & point = path.points[i];
    const double step = seconds(point) - seconds(last);
    ASSERT_GT(step, 0);
    ASSERT_LE(step, 0.01 + 1e-6);
    // The velocities say how the places and orientations change.
    const Vector3d speed = (vector(last.velocities.at(0).linear) +
      vector(point.velocities.at(0).linear)) / 2;
    EXPECT_LT((place(point) - place(last) - speed * step).norm(), 1e-4);
    const Vector3d turning = (vector(last.velocities.at(0).angular) +
      vector(point.velocities.at(0).angular)) / 2 * step;
    const Eigen::AngleAxisd turn(orientation(point) * orientation(last).conjugate());
    EXPECT_LT((turn.angle() * turn.axis() - turning).norm(), 1e-3);
  }

  // Just before the hit, it is about as planned.
  const auto & near = path.points.at(static_cast<std::size_t>(hit_s / 0.01));
  const double left = hit_s - seconds(near);
  const Vector3d velocity = vector(hit.velocity);
  EXPECT_LT((place(near) + left * velocity - vector(hit.position)).norm(), 1e-3);
  EXPECT_LT((vector(near.velocities.at(0).linear) - velocity).norm(), 0.05);
  EXPECT_LT((orientation(near) * Vector3d::UnitX() - vector(hit.facing)).norm(), 1e-3);
}

TEST_F(RacketPathPlannerNodeTest, ANewPathBeginsWhereTheOldOneIsThen)
{
  const auto hit_time = in(1);
  const auto old = answer(hit_at(hit_time));
  spin_until([] {return false;}, 300ms);
  Hit hit = hit_at(hit_time);
  hit.position.y = 0.3;
  const auto changed = answer(hit);
  const double later =
    (rclcpp::Time(changed.header.stamp) - rclcpp::Time(old.header.stamp)).seconds();
  ASSERT_GT(later, 0.25);
  const auto & last = old.points.at(static_cast<std::size_t>(later / 0.01));
  const Vector3d expected =
    place(last) + (later - seconds(last)) * vector(last.velocities.at(0).linear);
  EXPECT_GT((expected - kHome).norm(), 0.01);
  EXPECT_LT((place(changed.points.front()) - expected).norm(), 1e-3);

  // And without a hit, it goes home from there.
  Hit none;
  none.status = Hit::NO_SHOT;
  const auto home = answer(none);
  EXPECT_NEAR(seconds(home.points.back()), 0.5, 1e-5);
  EXPECT_LT((place(home.points.back()) - kHome).norm(), 1e-9);
}

TEST_F(RacketPathPlannerNodeTest, RefusesToStartWithoutGoodSettings)
{
  const double nan = std::nan("");
  const std::vector<std::vector<rclcpp::Parameter>> bad{
    {settings()[0]}, {settings()[1]},
    {settings()[0], {"start_ahead_s", -0.1}}, {settings()[0], {"start_ahead_s", nan}},
    {settings()[1], {"home", std::vector<double>{-1.5, 0.1}}},
    {settings()[1], {"home", std::vector<double>{-1.5, nan, 0.4}}}};
  for (const auto & parameters : bad) {
    EXPECT_THROW(
      RacketPathPlannerNode(rclcpp::NodeOptions().parameter_overrides(parameters)),
      std::invalid_argument);
  }
}

}  // namespace
