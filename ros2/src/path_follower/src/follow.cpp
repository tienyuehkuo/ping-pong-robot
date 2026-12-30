#include "path_follower/follow.hpp"

namespace path_follower
{

namespace
{
/// The shortest turn that leads from one to the other, as its axis times its angle.
Eigen::Vector3d turn_between(const Eigen::Quaterniond & from, const Eigen::Quaterniond & to)
{
  Eigen::Quaterniond turn = to * from.conjugate();
  if (turn.w() < 0) {
    turn.coeffs() *= -1;
  }
  const Eigen::AngleAxisd angle_axis(turn);
  return angle_axis.angle() * angle_axis.axis();
}
}  // namespace

Velocity velocity_to_follow(
  const Paths & paths, const Pose & measured, double measured_at_s, const FollowSettings & settings)
{
  const Pose wanted = paths.at(measured_at_s).pose;
  Velocity velocity = paths.at(measured_at_s + settings.arm_delay_s).velocity;
  velocity.linear += settings.correction_per_s * (wanted.place - measured.place);
  velocity.angular += settings.correction_per_s * turn_between(measured.turn, wanted.turn);
  return velocity;
}

}  // namespace path_follower
