#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <gz/math/Vector3.hh>
#include <nlohmann/json.hpp>
#include "ball_aerodynamics_data.hh"

namespace ping_pong_sim
{
struct AerodynamicWrench
{
  gz::math::Vector3d force{0, 0, 0};
  gz::math::Vector3d torque{0, 0, 0};
  bool provisionalContinuation{false};
  std::string regime;
};

class BallAerodynamics
{
  public: explicit BallAerodynamics(std::string _profile = "conti2026")
      : profile(std::move(_profile))
  {
    if (profile != "conti2026" && profile != "spindoe" &&
        profile != "baseline" && profile != "off")
      throw std::invalid_argument("unknown aerodynamic profile: " + profile);
    const auto source = nlohmann::json::parse(gazebo_native_data::kConti2026Json);
    for (const auto &row : source.at("drag"))
      drag.push_back({row.at("speed").get<double>(),
          row.at("spin_ratio").get<std::vector<double>>(),
          row.at("cd").get<std::vector<double>>()});
    for (const auto &row : source.at("magnus"))
      magnus.push_back({row.at("speed").get<double>(), row.at("m1").get<double>(),
          row.at("s").get<double>(), row.at("omega_b").get<double>(),
          row.at("a").get<double>(), row.at("b").get<double>(), row.at("c").get<double>()});
    if (profile == "spindoe")
    {
      const auto fit = nlohmann::json::parse(gazebo_native_data::kSpinDoeFitJson);
      dragScale = fit.at("drag_scale").get<double>();
      magnusScale = fit.at("magnus_scale").get<double>();
    }
  }

  public: AerodynamicWrench Wrench(const gz::math::Vector3d &_v,
      const gz::math::Vector3d &_w) const
  {
    if (!_v.IsFinite() || !_w.IsFinite())
      throw std::invalid_argument("aerodynamics requires finite vectors");
    if (profile == "off") return {{0,0,0}, {0,0,0}, false, "off"};
    if (profile == "baseline") return Provisional(_v, _w, "baseline");
    const double speed = _v.Length(), omega = _w.Length();
    // Explicit continuation policy for a complete simulation, not a claim
    // that the source measured these states. The flag is exported in telemetry.
    if (speed <= 1e-12)
      return Provisional(_v, _w, "unsupported published regime: zero-speed limit");
    if (speed > 30 || omega > 1000 || 0.02*omega/speed > 2)
      return Provisional(_v, _w, "unsupported published regime: speed/spin envelope");
    const double ratio = 0.02*omega/speed;
    double cd = 0, cm = 0;
    auto interpolateRows = [speed](const auto &_rows, auto evaluate, bool extrapolate)
    {
      size_t hi = 0;
      while (hi < _rows.size() && _rows[hi].speed < speed) ++hi;
      if (hi == 0) return evaluate(_rows.front());
      if (hi == _rows.size())
      {
        if (!extrapolate) return evaluate(_rows.back());
        hi = _rows.size()-1;
      }
      const auto &a = _rows[hi-1], &b = _rows[hi];
      return evaluate(a) + (speed-a.speed)*(evaluate(b)-evaluate(a))/(b.speed-a.speed);
    };
    cd = dragScale*interpolateRows(drag, [ratio](const DragRow &_row)
        { return Interpolate(ratio, _row.ratios, _row.values); }, true);
    cm = magnusScale*interpolateRows(magnus, [omega](const MagnusRow &_row)
        { return std::max(0.0, omega <= _row.breakOmega ? _row.m1*omega+_row.s
            : _row.a*omega*omega+_row.b*omega+_row.c); }, false);
    constexpr double pi = 3.14159265358979323846, rho = 1.225, r = 0.02;
    const auto force = _v*(-0.5*rho*pi*r*r*cd*speed) +
        _w.Cross(_v)*(rho*(4.0/3.0)*pi*r*r*r*cm);
    return {force, {0,0,0}, false, "published"};
  }

  private: struct DragRow { double speed; std::vector<double> ratios, values; };
  private: struct MagnusRow { double speed, m1, s, breakOmega, a, b, c; };
  private: static double Interpolate(double x, const std::vector<double> &_xs,
      const std::vector<double> &_ys)
  {
    if (x <= _xs.front()) return _ys.front();
    if (x >= _xs.back()) return _ys.back();
    const auto hi = std::upper_bound(_xs.begin(), _xs.end(), x)-_xs.begin();
    return _ys[hi-1] + (x-_xs[hi-1])*(_ys[hi]-_ys[hi-1])/(_xs[hi]-_xs[hi-1]);
  }

  private: static AerodynamicWrench Provisional(const gz::math::Vector3d &_v,
      const gz::math::Vector3d &_w, const std::string &_regime)
  {
    constexpr double r=0.02, inertia=7.2e-7, rho=1.225, pi=3.14159265358979323846;
    const double speed=_v.Length(), factor=0.5*rho*pi*r*r;
    auto force = _v*(-factor*0.47*speed);
    const auto cross = _w.Cross(_v);
    if (speed > 1e-12 && cross.Length() > 1e-12)
    {
      const double cl = std::min(0.6, 0.6*r*cross.Length()/(speed*speed));
      force += cross*(factor*cl*speed*speed/cross.Length());
    }
    return {force, _w*(-inertia*0.1), _regime != "baseline", _regime};
  }

  private: std::string profile;
  private: double dragScale{1}, magnusScale{1};
  private: std::vector<DragRow> drag;
  private: std::vector<MagnusRow> magnus;
};
}
