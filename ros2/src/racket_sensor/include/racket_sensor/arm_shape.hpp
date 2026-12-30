#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <kdl/chain.hpp>

namespace racket_sensor
{

/// Where the racket is, which way it is turned, and how it moves, all seen from the arm's base frame.
struct RacketState
{
  Eigen::Vector3d place;
  Eigen::Quaterniond turn;
  Eigen::Vector3d velocity;
  Eigen::Vector3d angular_velocity;
};

/// Finds the racket from the joints, with the lengths and axes of the arm's description.
class ArmShape
{
public:
  /// The description is the text of a URDF file. Throws std::invalid_argument if it cannot be read,
  /// or if no joints lead from the base to the racket.
  ArmShape(const std::string & description, const std::string & base, const std::string & racket);

  /// The joints may come in any order, along with others. Gives nothing if the angle or speed of
  /// one of the arm's joints is missing.
  std::optional<RacketState> racket(
    const std::vector<std::string> & joints, const std::vector<double> & angles,
    const std::vector<double> & speeds) const;

private:
  KDL::Chain chain_;
};

}  // namespace racket_sensor
