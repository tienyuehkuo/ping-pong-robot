#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "racket_path/racket_path_planner_node.hpp"

using ping_pong_interfaces::msg::Hit;
using ping_pong_interfaces::msg::RacketState;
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

/// Tests of other packages run at the same time and use the same topics.
constexpr char kOwnTopics[] = "__ns:=/racket_path_planner_test";

class RacketPathPlannerNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  using Path = MultiDOFJointTrajectory;

  void SetUp() override
  {
    const rclcpp::NodeOptions own = rclcpp::NodeOptions().arguments({"--ros-args", "-r", kOwnTopics});
    node_ = std::make_shared<RacketPathPlannerNode>(
      rclcpp::NodeOptions(own).parameter_overrides(settings()));
    tester_ = std::make_shared<rclcpp::Node>("tester", own);
    planner_ = tester_->create_publisher<Hit>("hit", rclcpp::QoS(1));
    arm_ = tester_->create_publisher<RacketState>("racket_state", rclcpp::QoS(1));
    executor_.add_node(node_);
    executor_.add_node(tester_);
    subscription_ = tester_->create_subscription<Path>(
      "racket_path", rclcpp::QoS(100).transient_local(),
      [this](const Path & path) {paths_.push_back(path);});
    spin_until([this] {
        return planner_->get_subscription_count() && arm_->get_subscription_count() &&
               !paths_.empty();
      });
  }

  /// All paths of the next moments.
  std::vector<Path> listen(std::chrono::milliseconds time)
  {
    paths_.clear();
    spin_until([] {return false;}, time);
    return paths_;
  }

  /// The first path from now on for which this is true.
  std::optional<Path> first(const std::function<bool(const Path &)> & wanted)
  {
    paths_.clear();
    std::optional<Path> found;
    std::size_t seen = 0;
    spin_until([&] {
        for (; seen < paths_.size() && !found; ++seen) {
          if (wanted(paths_[seen])) {
            found = paths_[seen];
          }
        }
        return found.has_value();
      }, 2s);
    return found;
  }

  /// Says that the racket stands this far above home.
  void measure_above_home(double metres, const rclcpp::Time & measured_at)
  {
    RacketState racket;
    racket.header.stamp = measured_at;
    racket.header.frame_id = "table";
    racket.pose.position.x = kHome.x();
    racket.pose.position.y = kHome.y();
    racket.pose.position.z = kHome.z() + metres;
    arm_->publish(racket);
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
  rclcpp::Publisher<RacketState>::SharedPtr arm_;
  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<Path> paths_;
};

double length(const MultiDOFJointTrajectory & path)
{
  return seconds(path.points.back());
}

TEST_F(RacketPathPlannerNodeTest, SaysOnceThatTheRacketBelongsHome)
{
  ASSERT_EQ(paths_.size(), 1u);
  EXPECT_EQ(paths_[0].header.frame_id, "table");
  ASSERT_EQ(paths_[0].points.size(), 1u);
  EXPECT_LT((place(paths_[0].points[0]) - kHome).norm(), 1e-9);
  EXPECT_NEAR(orientation(paths_[0].points[0]).w(), 1, 1e-9);
  // Without a hit and without a measured racket, that does not change.
  Hit none;
  none.status = Hit::NO_FLIGHT;
  planner_->publish(none);
  EXPECT_TRUE(listen(200ms).empty());
}

TEST_F(RacketPathPlannerNodeTest, SendsTheWayToTheHitAndHome)
{
  const rclcpp::Time before = tester_->now();
  const Hit hit = hit_at(in(1));
  planner_->publish(hit);
  const auto found = first([](const auto & path) {return length(path) > 0.6;});
  ASSERT_TRUE(found);
  const auto & path = *found;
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
  Hit hit = hit_at(in(1));
  planner_->publish(hit);
  const auto old = first([](const auto & path) {return length(path) > 0.6;});
  ASSERT_TRUE(old);
  spin_until([] {return false;}, 300ms);
  hit.position.y = 0.3;
  planner_->publish(hit);
  const auto changed = first([](const auto & path) {
        return std::any_of(path.points.begin(), path.points.end(), [](const auto & point) {
                   return place(point).y() > 0.25;
                 });
      });
  ASSERT_TRUE(changed);
  const double later =
    (rclcpp::Time(changed->header.stamp) - rclcpp::Time(old->header.stamp)).seconds();
  ASSERT_GT(later, 0.25);
  const auto & last = old->points.at(static_cast<std::size_t>(later / 0.01));
  const Vector3d expected =
    place(last) + (later - seconds(last)) * vector(last.velocities.at(0).linear);
  EXPECT_GT((expected - kHome).norm(), 0.01);
  EXPECT_LT((place(changed->points.front()) - expected).norm(), 1e-3);

  // And without a hit, it goes home from there.
  Hit none;
  none.status = Hit::NO_SHOT;
  planner_->publish(none);
  const auto home = first([](const auto & path) {return length(path) < 0.55;});
  ASSERT_TRUE(home);
  EXPECT_NEAR(length(*home), 0.5, 1e-5);
  EXPECT_LT((place(home->points.back()) - kHome).norm(), 1e-9);
}

TEST_F(RacketPathPlannerNodeTest, ReplansAMeasuredRacketUntilShortlyBeforeTheHit)
{
  const rclcpp::Time hit_time = in(0.4);
  planner_->publish(hit_at(hit_time));
  const auto arm = tester_->create_wall_timer(4ms, [this] {measure_above_home(0, tester_->now());});
  std::size_t before = 0, after = 0;
  for (const auto & path : listen(700ms)) {
    const double left = (hit_time - rclcpp::Time(path.header.stamp, RCL_ROS_TIME)).seconds();
    EXPECT_TRUE(left >= 0.1 || left <= 0) << left;
    before += left > 0;
    after += left <= 0;
  }
  EXPECT_GT(before, 10u);
  EXPECT_GT(after, 10u);
}

TEST_F(RacketPathPlannerNodeTest, APathBeginsWithTheMeasurementAndItsTime)
{
  const rclcpp::Time measured_at = tester_->now();
  measure_above_home(0.02, measured_at);
  const auto paths = listen(200ms);
  // One measurement gives one path.
  ASSERT_EQ(paths.size(), 1u);
  EXPECT_EQ(rclcpp::Time(paths[0].header.stamp, RCL_ROS_TIME), measured_at);
  EXPECT_LT((place(paths[0].points.front()) - kHome - Vector3d(0, 0, 0.02)).norm(), 1e-9);
  EXPECT_LT((place(paths[0].points.back()) - kHome).norm(), 1e-9);
}

/// At home, a path takes 0.1 s, which is just ten steps.
TEST_F(RacketPathPlannerNodeTest, NoTwoPointsHaveTheSameTime)
{
  // Early times, as in a simulation. Late ones are too coarse to show it.
  rclcpp::Time time(20, 0, RCL_ROS_TIME);
  const auto arm = tester_->create_wall_timer(2ms, [&] {
        time = time + rclcpp::Duration(2ms);
        measure_above_home(0, time);
      });
  const auto paths = listen(300ms);
  EXPECT_GT(paths.size(), 50u);
  for (const auto & path : paths) {
    for (std::size_t i = 1; i < path.points.size(); ++i) {
      ASSERT_GT(seconds(path.points[i]) - seconds(path.points[i - 1]), 1e-7);
    }
  }
}

TEST_F(RacketPathPlannerNodeTest, ANewHitIsPlannedFromTheLastMeasurement)
{
  const rclcpp::Time measured_at = tester_->now();
  measure_above_home(0.02, measured_at);
  listen(50ms);
  planner_->publish(hit_at(in(1)));
  const auto paths = listen(100ms);
  ASSERT_EQ(paths.size(), 1u);
  EXPECT_GT(length(paths[0]), 1.4);
  EXPECT_EQ(rclcpp::Time(paths[0].header.stamp, RCL_ROS_TIME), measured_at);
  EXPECT_LT((place(paths[0].points.front()) - kHome - Vector3d(0, 0, 0.02)).norm(), 1e-9);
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
