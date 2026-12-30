#include "racket_sensor/arm_shape.hpp"

#include <algorithm>
#include <cstddef>
#include <stdexcept>

#include <kdl/chainfksolvervel_recursive.hpp>
#include <kdl/framevel.hpp>
#include <kdl/jntarrayvel.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace racket_sensor
{

namespace
{
Eigen::Vector3d to_eigen(const KDL::Vector & vector)
{
  return {vector.x(), vector.y(), vector.z()};
}
}  // namespace

ArmShape::ArmShape(
  const std::string & description, const std::string & base, const std::string & racket)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(description, tree)) {
    throw std::invalid_argument("the arm's description cannot be read");
  }
  if (!tree.getChain(base, racket, chain_) || chain_.getNrOfJoints() == 0) {
    throw std::invalid_argument("no joints lead from '" + base + "' to '" + racket + "'");
  }
}

std::optional<RacketState> ArmShape::racket(
  const std::vector<std::string> & joints, const std::vector<double> & angles,
  const std::vector<double> & speeds) const
{
  KDL::JntArrayVel ordered(chain_.getNrOfJoints());
  unsigned int filled = 0;
  for (const auto & segment : chain_.segments) {
    const auto & joint = segment.getJoint();
    if (joint.getType() == KDL::Joint::Fixed) {
      continue;
    }
    const auto found = std::find(joints.begin(), joints.end(), joint.getName());
    const auto index = static_cast<std::size_t>(found - joints.begin());
    if (index >= angles.size() || index >= speeds.size()) {
      return std::nullopt;
    }
    ordered.q(filled) = angles[index];
    ordered.qdot(filled) = speeds[index];
    ++filled;
  }

  KDL::FrameVel frame;
  KDL::ChainFkSolverVel_recursive(chain_).JntToCart(ordered, frame);
  RacketState state;
  state.place = to_eigen(frame.p.p);
  frame.M.R.GetQuaternion(state.turn.x(), state.turn.y(), state.turn.z(), state.turn.w());
  state.velocity = to_eigen(frame.p.v);
  state.angular_velocity = to_eigen(frame.M.w);
  return state;
}

}  // namespace racket_sensor
