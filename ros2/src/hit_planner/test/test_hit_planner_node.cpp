#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "ball_physics/contact_model.hpp"
#include "hit_planner/hit_planner_node.hpp"

using ball_physics::Ball;
using ping_pong_interfaces::msg::Flight;
using ping_pong_interfaces::msg::Hit;
using ping_pong_interfaces::msg::Target;
using hit_planner::HitPlannerNode;
using Eigen::Vector3d;
using namespace std::chrono_literals;

namespace
{

const ball_physics::FlightModel kAir({.drag = 0.134, .curve = 0.00342});
const ball_physics::ContactModel kTable({.bounciness = 0.85, .friction = 0.3});
const ball_physics::ContactModel kRacket({.bounciness = 0.8, .friction = 0.4});
const ball_physics::PathPrediction kPath(kAir, kTable);
/// It bounces on our side, and then rises to about 21 cm.
const Ball kServe{{0.5, 0.1, 0.3}, {-4, -0.2, 0}, {0, -50, 0}};
constexpr std::int64_t kStampNs = 1'700'000'000'000'000'000;

std::vector<rclcpp::Parameter> settings()
{
  return {
    {"air.drag", 0.134}, {"air.curve", 0.00342},
    {"table.bounciness", 0.85}, {"table.friction", 0.3},
    {"racket.bounciness", 0.8}, {"racket.friction", 0.4},
    {"lowest_hit_z", 0.1},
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

Target to_target(double x, double y)
{
  Target target;
  target.x = x;
  target.y = y;
  target.flight_time_s = 0.5;
  return target;
}

Vector3d vector(const auto & message)
{
  return {message.x, message.y, message.z};
}

double seconds_after_stamp(const builtin_interfaces::msg::Time & time)
{
  return (rclcpp::Time(time).nanoseconds() - kStampNs) * 1e-9;
}

class HitPlannerNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<HitPlannerNode>(
      rclcpp::NodeOptions().parameter_overrides(settings()));
    tester_ = std::make_shared<rclcpp::Node>("tester");
    // As the estimator sends them.
    estimator_ = tester_->create_publisher<Flight>("flight", rclcpp::QoS(rclcpp::KeepAll()));
    aimer_ = tester_->create_publisher<Target>("target", 1);
    subscription_ = tester_->create_subscription<Hit>(
      "hit", 1, [this](const Hit & hit) {newest_ = hit;});
    aim_subscription_ = tester_->create_subscription<Target>(
      "aim", rclcpp::QoS(1).transient_local(), [this](const Target & target) {aim_ = target;});
    executor_.add_node(node_);
    executor_.add_node(tester_);
    spin_until(
      [this] {
        return estimator_->get_subscription_count() && aimer_->get_subscription_count() &&
               subscription_->get_publisher_count();
      });
  }

  Hit answer(const Flight & flight)
  {
    newest_.reset();
    estimator_->publish(flight);
    spin_until([this] {return newest_.has_value();});
    return newest_.value();
  }

  /// Sends a target and gives the planner time to hear it.
  void aim(const Target & target)
  {
    aimer_->publish(target);
    const auto end = std::chrono::steady_clock::now() + 200ms;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
    }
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
  rclcpp::Publisher<Target>::SharedPtr aimer_;
  rclcpp::Subscription<Hit>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Target>::SharedPtr aim_subscription_;
  std::optional<Hit> newest_;
  std::optional<Target> aim_;
};

TEST_F(HitPlannerNodeTest, AHitAsDescribedSendsTheBallToTheTarget)
{
  const Hit hit = answer(to_message(kServe));
  ASSERT_EQ(hit.status, Hit::PLANNED);
  EXPECT_EQ(rclcpp::Time(hit.header.stamp).nanoseconds(), kStampNs);
  EXPECT_EQ(hit.header.frame_id, "table");

  // The racket touches the ball where the ball is at that moment.
  const Ball arriving = kPath.after(kServe, seconds_after_stamp(hit.hit_time));
  EXPECT_LT(arriving.position.x(), -0.5);  // After the bounce,
  EXPECT_NEAR(arriving.velocity.z(), 0, 1e-4);  // at the top.
  EXPECT_NEAR(vector(hit.facing).norm(), 1, 1e-9);
  EXPECT_LT((vector(hit.position) + 0.02 * vector(hit.facing) - arriving.position).norm(), 1e-4);

  const Ball after = kRacket.after(arriving, vector(hit.facing), vector(hit.velocity));
  const double landing_s =
    seconds_after_stamp(hit.landing_time) - seconds_after_stamp(hit.hit_time);
  EXPECT_NEAR(landing_s, 0.5, 1e-6);
  EXPECT_LT((kAir.after(after, landing_s).position - Vector3d(0.7, 0.2, 0.02)).norm(), 2e-3);

  ASSERT_EQ(hit.return_path.size(), 51u);
  EXPECT_LT((vector(hit.return_path.front()) - arriving.position).norm(), 1e-4);
  EXPECT_LT((vector(hit.return_path[20]) - kAir.after(after, 0.2).position).norm(), 2e-3);
  EXPECT_LT((vector(hit.return_path.back()) - Vector3d(0.7, 0.2, 0.02)).norm(), 1e-3);
}

void expect_landing(const Hit & hit, double x, double y)
{
  ASSERT_EQ(hit.status, Hit::PLANNED);
  EXPECT_LT((vector(hit.return_path.back()) - Vector3d(x, y, 0.02)).norm(), 2e-3);
}

TEST_F(HitPlannerNodeTest, AimsAtTheNewestTarget)
{
  aim(to_target(1.0, 0.3));
  aim(to_target(1.0, -0.3));
  expect_landing(answer(to_message(kServe)), 1.0, -0.3);
}

TEST_F(HitPlannerNodeTest, KeepsTheTargetWhileAHitIsPlanned)
{
  expect_landing(answer(to_message(kServe)), 0.7, 0.2);
  aim(to_target(1.0, -0.3));
  expect_landing(answer(to_message(kServe)), 0.7, 0.2);
  // The ball was hit, so its flight is not known for a moment. The next one gets the new target.
  Flight unknown = to_message(kServe);
  unknown.known = false;
  EXPECT_EQ(answer(unknown).status, Hit::NO_FLIGHT);
  expect_landing(answer(to_message(kServe)), 1.0, -0.3);
}

TEST_F(HitPlannerNodeTest, IgnoresAnImpossibleTarget)
{
  aim(to_target(-0.7, 0.0));  // On our own half.
  aim(to_target(1.5, 0.0));  // Behind the table,
  aim(to_target(0.7, 0.8));  // and beside it.
  aim(to_target(std::nan(""), 0.0));
  aim(Target());
  expect_landing(answer(to_message(kServe)), 0.7, 0.2);
}

TEST_F(HitPlannerNodeTest, RefusesAFlightLongerThanTheLongest)
{
  // Planning one of these would never end.
  for (const double seconds : {1.01, 1e20}) {
    SCOPED_TRACE(seconds);
    Target slow = to_target(1.0, -0.3);
    slow.flight_time_s = seconds;
    aim(slow);
    expect_landing(answer(to_message(kServe)), 0.7, 0.2);
    Flight unknown = to_message(kServe);
    unknown.known = false;
    answer(unknown);
  }
}

TEST_F(HitPlannerNodeTest, SurvivesTargetsThatNoRacketCanReach)
{
  Target sudden = to_target(1.0, 0.0), spinning = sudden;
  sudden.flight_time_s = 1e-300;
  spinning.spin.y = 1e300;
  for (const Target & target : {sudden, spinning}) {
    aim(target);
    answer(to_message(kServe));
    Flight unknown = to_message(kServe);
    unknown.known = false;
    EXPECT_EQ(answer(unknown).status, Hit::NO_FLIGHT);
  }
  aim(to_target(1.0, -0.3));
  expect_landing(answer(to_message(kServe)), 1.0, -0.3);
}

TEST_F(HitPlannerNodeTest, TellsWhichTargetIsInUse)
{
  // The one from the settings was told before anybody listened.
  spin_until([this] {return aim_.has_value();});
  ASSERT_TRUE(aim_);
  EXPECT_EQ(aim_->x, 0.7);
  EXPECT_EQ(aim_->y, 0.2);
  EXPECT_EQ(aim_->flight_time_s, 0.5);
  EXPECT_EQ(aim_->spin.y, 20);
  EXPECT_EQ(answer(to_message(kServe)).status, Hit::PLANNED);
  aim(to_target(1.0, -0.3));
  EXPECT_EQ(aim_->x, 0.7);  // The new one still waits.
  Flight unknown = to_message(kServe);
  unknown.known = false;
  answer(unknown);
  spin_until([this] {return aim_->x == 1.0;});
  EXPECT_EQ(aim_->x, 1.0);
  aim(to_target(-1.0, 0.0));  // Refused.
  EXPECT_EQ(aim_->x, 1.0);
}

TEST_F(HitPlannerNodeTest, SaysWhyThereIsNoHit)
{
  Flight unknown = to_message(kServe);
  unknown.known = false;
  EXPECT_EQ(answer(unknown).status, Hit::NO_FLIGHT);
  EXPECT_EQ(answer(to_message(kServe, 2)).status, Hit::BOUNCED_TWICE);
  // It already bounced once and falls again, so it is past the top.
  EXPECT_EQ(answer(to_message(kServe, 1)).status, Hit::NEVER_THERE);
  const Ball away{{-0.5, 0, 0.3}, {4, 0, 1}, {0, 0, 0}};
  EXPECT_EQ(answer(to_message(away, 1)).status, Hit::NEVER_THERE);
  const Ball smash{{0.5, 0, 0.3}, {-15, 0, 0}, {0, 0, 0}};
  EXPECT_EQ(answer(to_message(smash)).status, Hit::NO_BOUNCE);
  const Ball low{{-0.9, 0, 0.05}, {-4, 0, 0.5}, {0, 0, 0}};
  EXPECT_EQ(answer(to_message(low, 1)).status, Hit::TOO_LOW);
  // After all that it still plans.
  EXPECT_EQ(answer(to_message(kServe)).status, Hit::PLANNED);
}

TEST_F(HitPlannerNodeTest, RefusesToStartWithoutGoodSettings)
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
        HitPlannerNode(rclcpp::NodeOptions().parameter_overrides(bad)), std::invalid_argument);
    }
  }
}

}  // namespace
