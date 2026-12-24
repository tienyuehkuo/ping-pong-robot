#pragma once

#include <cmath>
#include <string>
#include <gz/math/Vector3.hh>
#include <nlohmann/json.hpp>
#include "ball_contact_data.hh"

namespace ping_pong_sim
{
struct BallContactParameters
{
  double restitution;
  double friction;
  bool empirical;
  std::string regime;
};

class BallContact
{
  public: BallContact() : data(nlohmann::json::parse(kBallContactData)) {}

  public: BallContactParameters Reference(const std::string &_reason) const
  {
    return {data.at("reference_restitution").get<double>(),
            data.at("reference_friction").get<double>(), false, _reason};
  }

  public: BallContactParameters Table(const gz::math::Vector3d &_v,
      const gz::math::Vector3d &_w) const
  {
    // A horizontal rotation is allowed; the source still requires planar
    // backspin. Do not apply a backspin fit to arbitrary topspin/side-spin.
    const double speed = std::hypot(_v.X(), _v.Y());
    if (speed < 1e-12 || _v.Z() >= 0)
      return Reference("table-reference: no supported planar backspin");
    const double wx = (_w.X()*_v.X() + _w.Y()*_v.Y()) / speed;
    const double wy = (-_w.X()*_v.Y() + _w.Y()*_v.X()) / speed;
    if (std::abs(wx) + std::abs(_w.Z()) > 1e-7 || speed*wy > 1e-7)
      return Reference("table-reference: spin outside Inaba backspin scope");
    const double normalKmh = -3.6*_v.Z();
    const auto slip = gz::math::Vector3d(_v.X(), _v.Y(), 0) +
        _w.Cross(gz::math::Vector3d(0, 0, -0.02));
    const double slipKmh = 3.6*slip.Length();
    const auto &source = data.at("inaba");
    const auto &normalRange = source.at("normal_speed_kmh");
    const auto &slipRange = source.at("contact_slip_kmh");
    if (normalKmh < normalRange.at(0).get<double>() ||
        normalKmh > normalRange.at(1).get<double>() ||
        slipKmh < slipRange.at(0).get<double>() ||
        slipKmh > slipRange.at(1).get<double>())
      return Reference("table-reference: outside Inaba normal/slip range");
    const auto &fit = source.at("fits").at("plastic");
    return {fit.at("e_intercept").get<double>() +
                fit.at("e_slope_per_kmh").get<double>()*normalKmh,
            fit.at("mu_intercept").get<double>() +
                fit.at("mu_slope_per_kmh").get<double>()*slipKmh,
            true, "inaba2017-plastic-backspin"};
  }

  private: nlohmann::json data;
};
}
