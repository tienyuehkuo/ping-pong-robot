#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "flight_estimator/flight_estimator_node.hpp"
#include "made_up_flight.hpp"

using flight_estimator::FlightEstimatorNode;
using flight_estimator::Line;
using ping_pong_interfaces::msg::Flight;
using ping_pong_interfaces::msg::SightLine;
using namespace std::chrono_literals;

namespace
{

const rclcpp::QoS kKeepAll{rclcpp::KeepAll()};

/// The same physics as the made-up flights.
std::vector<rclcpp::Parameter> settings()
{
  return {
    {"camera_error", kCameraError},
    {"air.drag", 0.134}, {"air.curve", 0.00342},
    {"floor_height", -0.76},
    {"table.bounciness", 0.85}, {"table.friction", 0.3},
  };
}

SightLine to_message(const Line & line)
{
  SightLine message;
  message.header.stamp = rclcpp::Time(std::llround(line.time_s * 1e9));
  message.status = SightLine::FOUND;
  message.origin.x = line.origin.x();
  message.origin.y = line.origin.y();
  message.origin.z = line.origin.z();
  message.direction.x = line.direction.x();
  message.direction.y = line.direction.y();
  message.direction.z = line.direction.z();
  return message;
}

Eigen::Vector3d vector(const auto & message)
{
  return {message.x, message.y, message.z};
}

class FlightEstimatorNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Publishes the messages, in turns from two observers, and collects the answers.
  std::vector<Flight> answers(const std::vector<SightLine> & messages, std::size_t expected)
  {
    const auto node = std::make_shared<FlightEstimatorNode>(
      rclcpp::NodeOptions().parameter_overrides(settings()));
    const auto tester = std::make_shared<rclcpp::Node>("tester");
    std::vector<Flight> flights;
    const rclcpp::Publisher<SightLine>::SharedPtr observers[] = {
      tester->create_publisher<SightLine>("sight_lines", kKeepAll),
      tester->create_publisher<SightLine>("sight_lines", kKeepAll)};
    const auto subscription = tester->create_subscription<Flight>(
      "flight", kKeepAll, [&flights](const Flight & flight) {flights.push_back(flight);});

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(tester);
    const auto limit = std::chrono::steady_clock::now() + 10s;
    const auto spin_until = [&](const auto & done) {
        while (!done() && std::chrono::steady_clock::now() < limit) {
          executor.spin_some(10ms);
        }
      };
    spin_until(
      [&] {
        return observers[0]->get_subscription_count() && observers[1]->get_subscription_count() &&
        subscription->get_publisher_count();
      });
    for (std::size_t i = 0; i < messages.size(); ++i) {
      observers[i % 2]->publish(messages[i]);
      executor.spin_some(10ms);
    }
    spin_until([&] {return flights.size() >= expected;});
    return flights;
  }
};

TEST_F(FlightEstimatorNodeTest, SaysWhereTheBallIsAndWhereItGoes)
{
  std::vector<SightLine> messages;
  for (const Line & line : lines_to(incoming_ball(), 0.3)) {
    messages.push_back(to_message(line));
  }
  const auto flights = answers(messages, messages.size());
  ASSERT_EQ(flights.size(), messages.size());
  EXPECT_FALSE(flights.front().known);
  EXPECT_TRUE(flights.front().path.empty());

  const Flight & last = flights.back();
  ASSERT_TRUE(last.known);
  EXPECT_EQ(last.header.stamp, messages.back().header.stamp);
  EXPECT_EQ(last.header.frame_id, "table");
  const auto now = kPath.after(flight_estimator::to_ball(incoming_ball()), 0.3);
  EXPECT_LT((vector(last.position) - now.position).norm(), 0.005);
  EXPECT_LT((vector(last.velocity) - now.velocity).norm(), 0.1);

  // Through the bounce and past the end of the table, down to the floor.
  ASSERT_GT(last.path.size(), 40u);
  EXPECT_EQ(last.path.front(), last.position);
  EXPECT_LT((vector(last.path[30]) - kPath.after(now, 0.3).position).norm(), 0.05);
  EXPECT_LT(last.path.back().x, -1.37);
  EXPECT_GE(last.path.back().z, -0.74);  // The middle of a ball that lies on the floor.
  EXPECT_LT(last.path.back().z, -0.65);
}

TEST_F(FlightEstimatorNodeTest, CountsTheBounceOnOurSide)
{
  std::vector<SightLine> messages;
  for (const Line & line : lines_to(incoming_ball(), 0.6)) {
    messages.push_back(to_message(line));
  }
  const auto flights = answers(messages, messages.size());
  ASSERT_EQ(flights.size(), messages.size());
  ASSERT_TRUE(flights.back().known);
  EXPECT_EQ(flights.back().bounces_on_our_side, 1u);
  for (const Flight & flight : flights) {
    // Before it bounces, the ball still falls.
    if (flight.known && flight.velocity.z < 0 && flight.position.x > -0.3) {
      EXPECT_EQ(flight.bounces_on_our_side, 0u);
    }
  }
}

TEST_F(FlightEstimatorNodeTest, AFlightIsOverOnceTheBallMustBeOnTheFloor)
{
  std::vector<SightLine> messages;
  for (const Line & line : lines_to(incoming_ball(), 0.3)) {
    messages.push_back(to_message(line));
  }
  // The next ball comes after a pause. One line is too few to say that the flight has changed.
  auto next = messages.front();
  next.header.stamp.sec += 3;
  messages.push_back(next);
  const auto flights = answers(messages, messages.size());
  ASSERT_EQ(flights.size(), messages.size());
  EXPECT_TRUE(flights[flights.size() - 2].known);
  EXPECT_FALSE(flights.back().known);
}

TEST_F(FlightEstimatorNodeTest, OnlyAnswersWhenTheBallWasFound)
{
  const auto lines = lines_to(incoming_ball(), 0.1);
  auto nothing = to_message(lines[0]), unclear = to_message(lines[1]);
  nothing.status = SightLine::NOT_FOUND;
  unclear.status = SightLine::AMBIGUOUS;
  const auto flights = answers({nothing, unclear, to_message(lines[2])}, 1);
  ASSERT_EQ(flights.size(), 1u);
  EXPECT_EQ(flights[0].header.stamp, to_message(lines[2]).header.stamp);
}

TEST_F(FlightEstimatorNodeTest, RefusesToStartWithoutGoodSettings)
{
  for (std::size_t i = 0; i < settings().size(); ++i) {
    SCOPED_TRACE(settings()[i].get_name());
    auto incomplete = settings(), impossible = settings();
    incomplete.erase(incomplete.begin() + i);
    impossible[i] = {impossible[i].get_name(), std::nan("")};
    for (const auto & bad : {incomplete, impossible}) {
      EXPECT_THROW(
        FlightEstimatorNode(rclcpp::NodeOptions().parameter_overrides(bad)),
        std::invalid_argument);
    }
  }
}

}  // namespace
