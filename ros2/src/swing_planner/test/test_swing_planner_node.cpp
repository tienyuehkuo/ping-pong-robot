#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "ball_physics/contact_model.hpp"
#include "swing_planner/swing_planner_node.hpp"

using ball_physics::Ball;
using ping_pong_interfaces::msg::Flight;
using ping_pong_interfaces::msg::Swing;
using swing_planner::SwingPlannerNode;
using Eigen::Vector3d;
using namespace std::chrono_literals;

namespace
{

const ball_physics::FlightModel kAir({.drag = 0.134, .curve = 0.00342});
const ball_physics::ContactModel kTable({.bounciness = 0.85, .friction = 0.3});
const ball_physics::ContactModel kRacket({.bounciness = 0.8, .friction = 0.4});
const ball_physics::PathPrediction kPath(kAir, kTable);
/// It bounces on our side, and is 16 cm high at the hit line.
const Ball kServe{{0.5, 0.1, 0.3}, {-4, -0.2, 0}, {0, -50, 0}};
constexpr std::int64_t kStampNs = 1'700'000'000'000'000'000;

std::vector<rclcpp::Parameter> settings()
{
  return {
    {"air.drag", 0.134}, {"air.curve", 0.00342},
    {"table.bounciness", 0.85}, {"table.friction", 0.3},
    {"racket.bounciness", 0.8}, {"racket.friction", 0.4},
    {"hit_line.x", -0.97}, {"hit_line.lowest_z", 0.1},
    {"net.clearance", 0.05}, {"net.longest_flight_s", 1.0},
    {"target.place", std::vector<double>{0.7, 0.2}},
    {"target.flight_time_s", 0.5},
    {"target.spin", std::vector<double>{0.0, 20.0, 0.0}},
  };
}

Flight to_message(const Ball & ball, unsigned bounces = 0)
{
  Flight flight;
  flight.header.stamp = rclcpp::Time(kStampNs);
  flight.header.frame_id = "table";
  flight.known = true;
  const auto copy = [](const Vector3d & from, auto & to) {
      to.x = from.x();
      to.y = from.y();
      to.z = from.z();
    };
  copy(ball.position, flight.position);
  copy(ball.velocity, flight.velocity);
  copy(ball.spin, flight.spin);
  flight.bounces_on_our_side = bounces;
  return flight;
}

Vector3d vector(const auto & message)
{
  return {message.x, message.y, message.z};
}

double seconds_after_stamp(const builtin_interfaces::msg::Time & time)
{
  return (rclcpp::Time(time).nanoseconds() - kStampNs) * 1e-9;
}

class SwingPlannerNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<SwingPlannerNode>(
      rclcpp::NodeOptions().parameter_overrides(settings()));
    tester_ = std::make_shared<rclcpp::Node>("tester");
    // As the estimator sends them.
    estimator_ = tester_->create_publisher<Flight>("flight", rclcpp::QoS(rclcpp::KeepAll()));
    subscription_ = tester_->create_subscription<Swing>(
      "swing", 1, [this](const Swing & swing) {newest_ = swing;});
    executor_.add_node(node_);
    executor_.add_node(tester_);
    spin_until(
      [this] {
        return estimator_->get_subscription_count() && subscription_->get_publisher_count();
      });
  }

  Swing answer(const Flight & flight)
  {
    newest_.reset();
    estimator_->publish(flight);
    spin_until([this] {return newest_.has_value();});
    return newest_.value();
  }

  void spin_until(const auto & done)
  {
    const auto limit = std::chrono::steady_clock::now() + 10s;
    while (!done() && std::chrono::steady_clock::now() < limit) {
      executor_.spin_some(10ms);
    }
  }

  std::shared_ptr<rclcpp::Node> node_, tester_;
  rclcpp::Publisher<Flight>::SharedPtr estimator_;
  rclcpp::Subscription<Swing>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<Swing> newest_;
};

TEST_F(SwingPlannerNodeTest, ASwingAsDescribedSendsTheBallToTheTarget)
{
  const Swing swing = answer(to_message(kServe));
  ASSERT_EQ(swing.status, Swing::PLANNED);
  EXPECT_EQ(rclcpp::Time(swing.header.stamp).nanoseconds(), kStampNs);
  EXPECT_EQ(swing.header.frame_id, "table");

  // The racket touches the ball where the ball is at that moment.
  const Ball arriving = kPath.after(kServe, seconds_after_stamp(swing.hit_time));
  EXPECT_NEAR(arriving.position.x(), -0.97, 1e-4);
  EXPECT_NEAR(vector(swing.facing).norm(), 1, 1e-9);
  EXPECT_LT((vector(swing.position) + 0.02 * vector(swing.facing) - arriving.position).norm(), 1e-4);

  const Ball after = kRacket.after(arriving, vector(swing.facing), vector(swing.velocity));
  const double landing_s =
    seconds_after_stamp(swing.landing_time) - seconds_after_stamp(swing.hit_time);
  EXPECT_NEAR(landing_s, 0.5, 1e-6);
  EXPECT_LT((kAir.after(after, landing_s).position - Vector3d(0.7, 0.2, 0.02)).norm(), 2e-3);

  ASSERT_EQ(swing.return_path.size(), 51u);
  EXPECT_LT((vector(swing.return_path.front()) - arriving.position).norm(), 1e-4);
  EXPECT_LT((vector(swing.return_path[20]) - kAir.after(after, 0.2).position).norm(), 2e-3);
  EXPECT_LT((vector(swing.return_path.back()) - Vector3d(0.7, 0.2, 0.02)).norm(), 1e-3);
}

TEST_F(SwingPlannerNodeTest, SaysWhyThereIsNoSwing)
{
  Flight unknown = to_message(kServe);
  unknown.known = false;
  EXPECT_EQ(answer(unknown).status, Swing::NO_FLIGHT);
  // It already bounced once, so the next bounce is one too many.
  EXPECT_EQ(answer(to_message(kServe, 1)).status, Swing::BOUNCED_TWICE);
  const Ball away{{-0.5, 0, 0.3}, {4, 0, 0}, {0, 0, 0}};
  EXPECT_EQ(answer(to_message(away, 1)).status, Swing::NEVER_THERE);
  const Ball smash{{0.5, 0, 0.3}, {-15, 0, 0}, {0, 0, 0}};
  EXPECT_EQ(answer(to_message(smash)).status, Swing::NO_BOUNCE);
  const Ball low{{-0.9, 0, 0.05}, {-4, 0, 0}, {0, 0, 0}};
  EXPECT_EQ(answer(to_message(low, 1)).status, Swing::TOO_LOW);
  // After all that it still plans.
  EXPECT_EQ(answer(to_message(kServe)).status, Swing::PLANNED);
}

TEST_F(SwingPlannerNodeTest, RefusesToStartWithoutGoodSettings)
{
  const double nan = std::nan("");
  for (std::size_t i = 0; i < settings().size(); ++i) {
    SCOPED_TRACE(settings()[i].get_name());
    auto incomplete = settings(), impossible = settings();
    incomplete.erase(incomplete.begin() + i);
    const auto & name = impossible[i].get_name();
    impossible[i] = impossible[i].get_type() == rclcpp::PARAMETER_DOUBLE ?
      rclcpp::Parameter(name, nan) : rclcpp::Parameter(name, std::vector<double>{nan, nan, nan});
    for (const auto & bad : {incomplete, impossible}) {
      EXPECT_THROW(
        SwingPlannerNode(rclcpp::NodeOptions().parameter_overrides(bad)), std::invalid_argument);
    }
  }
}

}  // namespace
