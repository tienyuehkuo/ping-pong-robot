#include <algorithm>
#include <chrono>
#include <memory>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/math/Helpers.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <nlohmann/json.hpp>

namespace ping_pong_sim
{
using Json = nlohmann::json;
using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;

class GazeboReturnSystem final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
  public: void Configure(const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &, gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &) override
  {
    world = _entity;
    ballModel = FindModel(_ecm, "ball");
    racketModel = FindModel(_ecm, "racket");
    if (ballModel == gz::sim::kNullEntity || racketModel == gz::sim::kNullEntity)
      throw std::runtime_error("world must contain models named ball and racket");
    ball = gz::sim::Model(ballModel).LinkByName(_ecm, "ball");
    racket = gz::sim::Model(racketModel).LinkByName(_ecm, "racket");
    if (ball == gz::sim::kNullEntity || racket == gz::sim::kNullEntity)
      throw std::runtime_error("ball and racket models need matching links");
    gz::sim::Link(ball).SetGravityEnabled(_ecm, false);
    gz::sim::Link(ball).EnableVelocityChecks(_ecm);
    gz::sim::Link(racket).EnableVelocityChecks(_ecm);
    telemetry = node.Advertise<gz::msgs::StringMsg>("/ping_pong/telemetry");
    node.Subscribe("/ping_pong/command", &GazeboReturnSystem::OnCommand, this);
    status = "ready";
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override
  {
    const double now = std::chrono::duration<double>(_info.simTime).count();
    std::lock_guard<std::mutex> lock(mutex);
    simTime = now;
    if (pendingReset) {
      samples.clear(); sampleIndex = 0; pendingLaunch = false;
      auto b = gz::sim::Link(ball); auto r = gz::sim::Link(racket);
      b.SetLinearVelocity(_ecm, Vector3d::Zero); b.SetAngularVelocity(_ecm, Vector3d::Zero);
      b.SetGravityEnabled(_ecm, false);
      gz::sim::Model(ballModel).SetWorldPoseCmd(_ecm, resetBall);
      gz::sim::Model(racketModel).SetWorldPoseCmd(_ecm, resetRacket);
      r.SetLinearVelocity(_ecm, Vector3d::Zero); r.SetAngularVelocity(_ecm, Vector3d::Zero);
      pendingReset = false; launched = false; status = "reset";
    }
    if (pendingLaunch) {
      samples.clear(); sampleIndex = 0;
      auto b = gz::sim::Link(ball);
      gz::sim::Model(ballModel).SetWorldPoseCmd(_ecm, launchPose);
      b.SetGravityEnabled(_ecm, true);
      b.SetLinearVelocity(_ecm, launchVelocity); b.SetAngularVelocity(_ecm, launchSpin);
      gz::sim::Model(racketModel).SetWorldPoseCmd(_ecm, resetRacket);
      auto r = gz::sim::Link(racket); r.SetLinearVelocity(_ecm, Vector3d::Zero); r.SetAngularVelocity(_ecm, Vector3d::Zero);
      pendingLaunch = false; launched = true; status = "launched";
    }
    if (launched) ApplyAerodynamics(_ecm);
    if (samples.empty()) return;
    if (now < samples.front().time) {
      StopRacket(_ecm);
      return;
    }
    while (sampleIndex + 1 < samples.size() && samples[sampleIndex + 1].time <= now)
      ++sampleIndex;
    if (now >= samples.back().time) {
      StopRacket(_ecm); samples.clear(); status = "stroke_complete";
      return;
    }
    const Sample &sample = samples[sampleIndex];
    auto link = gz::sim::Link(racket);
    const auto current = link.WorldPose(_ecm);
    if (!current) { status = "rejected: racket world pose unavailable"; samples.clear(); return; }
    Vector3d linear = sample.linear + (sample.position - current->Pos()) * 8.0;
    if (linear.Length() > 20.0) {
      ClampMagnitude(linear, 20.0);
      status = "tracking_clipped: linear speed";
    }
    // Jetty Link.hh defines velocity commands in the link frame; samples are world-frame.
    linear = current->Rot().Inverse().RotateVector(linear);
    link.SetLinearVelocity(_ecm, linear);
    Quaterniond delta = sample.pose.Rot() * current->Rot().Inverse();
    if (delta.W() < 0) delta = {-delta.W(), -delta.X(), -delta.Y(), -delta.Z()};
    // World-frame shortest rotation vector, not Euler-angle components.
    Vector3d imaginary(delta.X(), delta.Y(), delta.Z());
    const double sineHalf = imaginary.Length();
    const Vector3d angleError = sineHalf > 1e-12
      ? imaginary * (2.0 * std::atan2(sineHalf, delta.W()) / sineHalf)
      : Vector3d::Zero;
    Vector3d angular = sample.angular + angleError * 8.0;
    if (angular.Length() > 20.0) {
      ClampMagnitude(angular, 20.0);
      status = "tracking_clipped: angular speed";
    }
    angular = current->Rot().Inverse().RotateVector(angular);
    link.SetAngularVelocity(_ecm, angular);
  }

  public: void PostUpdate(const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.iterations % 16 != 0) return;
    const auto ballPose = gz::sim::Link(ball).WorldPose(_ecm);
    const auto racketPose = gz::sim::Link(racket).WorldPose(_ecm);
    if (!ballPose || !racketPose) return;
    Json out;
    out["time_s"] = std::chrono::duration<double>(_info.simTime).count();
    out["ball_position"] = Vector(ballPose->Pos());
    out["ball_velocity"] = Vector(gz::sim::Link(ball).WorldLinearVelocity(_ecm).value_or(Vector3d::Zero));
    out["racket_position"] = Vector(racketPose->Pos());
    { std::lock_guard<std::mutex> lock(mutex); out["trial"] = trial; out["plugin_status"] = status; }
    gz::msgs::StringMsg message; message.set_data(out.dump()); telemetry.Publish(message);
  }

  private: struct Sample { double time; Vector3d position, linear, angular; Pose3d pose; };
  private: gz::sim::Entity FindModel(gz::sim::EntityComponentManager &_ecm,
      const std::string &_name)
  {
    gz::sim::Entity result = gz::sim::kNullEntity;
    _ecm.Each<gz::sim::components::Name, gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity &_entity, const gz::sim::components::Name *_n,
          const gz::sim::components::ParentEntity *_parent) {
        if (_n->Data() == _name && _parent->Data() == world) {
          gz::sim::Model candidate(_entity);
          if (candidate.Valid(_ecm)) result = _entity;
        }
        return true;
      });
    return result;
  }
  private: static Json Vector(const Vector3d &_v) { return Json::array({_v.X(), _v.Y(), _v.Z()}); }
  private: static Vector3d ReadVector(const Json &_j)
  {
    if (!_j.is_array() || _j.size() != 3) throw std::runtime_error("expected finite 3-vector");
    for (const auto &v : _j) if (!v.is_number() || !std::isfinite(v.get<double>())) throw std::runtime_error("expected finite 3-vector");
    return {_j[0], _j[1], _j[2]};
  }
  private: static void ClampMagnitude(Vector3d &_v, double _limit)
  { const double length = _v.Length(); if (length > _limit) _v *= _limit / length; }
  private: void StopRacket(gz::sim::EntityComponentManager &_ecm)
  { auto link = gz::sim::Link(racket); link.SetLinearVelocity(_ecm, Vector3d::Zero); link.SetAngularVelocity(_ecm, Vector3d::Zero); }
  private: void ApplyAerodynamics(gz::sim::EntityComponentManager &_ecm)
  {
    auto link = gz::sim::Link(ball);
    const Vector3d v = link.WorldLinearVelocity(_ecm).value_or(Vector3d::Zero);
    const Vector3d w = link.WorldAngularVelocity(_ecm).value_or(Vector3d::Zero);
    constexpr double rho=1.225, radius=0.02, inertia=7.2e-7;
    constexpr double cd=0.47, liftSlope=0.6, maxCl=0.6, decay=0.1;
    const double speed=v.Length(); const double factor=0.5*rho*M_PI*radius*radius;
    Vector3d force = -factor*cd*speed*v;
    const Vector3d cross=w.Cross(v); const double crossNorm=cross.Length();
    if (speed > 1e-12 && crossNorm > 1e-12) {
      const double spinRatio=radius*crossNorm/(speed*speed);
      const double cl=std::min(maxCl,liftSlope*spinRatio);
      force += factor*cl*speed*speed*cross/crossNorm;
    }
    link.AddWorldWrench(_ecm, force, -inertia*decay*w);
  }
  private: void OnCommand(const gz::msgs::StringMsg &_msg)
  {
    std::lock_guard<std::mutex> lock(mutex);
    try {
      const Json j=Json::parse(_msg.data()); const std::string action=j.at("action").get<std::string>();
      if (action == "reset") { pendingReset=true; pendingLaunch=false; samples.clear(); trial=-1; status="reset_accepted"; return; }
      if (action == "launch") {
        if (!j.at("trial").is_number_integer()) throw std::runtime_error("integer trial required");
        const int requested=j.at("trial").get<int>(); if (requested < 0) throw std::runtime_error("invalid trial");
        launchPose={ReadVector(j.at("position")), Quaterniond::Identity};
        launchVelocity=ReadVector(j.at("velocity")); launchSpin=ReadVector(j.at("spin"));
        if (launchPose.Pos().Length()>100 || launchVelocity.Length()>100 || launchSpin.Length()>10000) throw std::runtime_error("launch state out of bounds");
        trial=requested; pendingLaunch=true; pendingReset=false; samples.clear(); status="launch_accepted"; return;
      }
      if (action != "stroke") throw std::runtime_error("unknown action");
      if (!j.at("trial").is_number_integer() || j.at("trial").get<int>() != trial) throw std::runtime_error("trial mismatch");
      if (!launched || pendingReset || pendingLaunch) throw std::runtime_error("trial not launched");
      const auto &array=j.at("samples");
      if (!array.is_array() || array.empty() || array.size()>20000) throw std::runtime_error("invalid sample count");
      std::vector<Sample> parsed; parsed.reserve(array.size()); double previous=-1;
      for (const auto &row: array) {
        if (!row.is_array() || row.size()!=14) throw std::runtime_error("sample must have 14 values");
        for (const auto &v: row) if (!v.is_number() || !std::isfinite(v.get<double>())) throw std::runtime_error("invalid sample number");
        const double t=row[0]; if (t<=previous || t<simTime || t-simTime>3) throw std::runtime_error("stale/out-of-range timestamp"); previous=t;
        Vector3d position{row[1],row[2],row[3]};
        Vector3d linear{row[8],row[9],row[10]};
        Vector3d angular{row[11],row[12],row[13]};
        if (position.Length()>100 || linear.Length()>100 || angular.Length()>1000)
          throw std::runtime_error("sample state out of bounds");
        Quaterniond q(row[4], row[5], row[6], row[7]);
        const double quaternionNorm = std::hypot(
          std::hypot(q.W(), q.X()), std::hypot(q.Y(), q.Z()));
        if (quaternionNorm < 0.9 || quaternionNorm > 1.1)
          throw std::runtime_error("invalid quaternion");
        q.Normalize();
        parsed.push_back({t,position,linear,angular,{position,q}});
      }
      samples=std::move(parsed); sampleIndex=0; status="stroke_accepted";
    } catch (const std::exception &e) { status=std::string("rejected: ")+e.what(); }
  }
  private: gz::transport::Node node; gz::transport::Node::Publisher telemetry;
  private: gz::sim::Entity world{gz::sim::kNullEntity}, ballModel{gz::sim::kNullEntity}, racketModel{gz::sim::kNullEntity}, ball{gz::sim::kNullEntity}, racket{gz::sim::kNullEntity};
  private: std::mutex mutex; double simTime{0}; int trial{-1}; bool pendingLaunch{false}, pendingReset{false}, launched{false}; std::string status{"starting"};
  private: Pose3d resetBall{-1.1,0,0.02,0,0,0}, resetRacket{1.9,-0.55,0.55,0,-1.57079632679,0}, launchPose;
  private: Vector3d launchVelocity, launchSpin; std::vector<Sample> samples; size_t sampleIndex{0};
};
}
GZ_ADD_PLUGIN(ping_pong_sim::GazeboReturnSystem, gz::sim::System,
  ping_pong_sim::GazeboReturnSystem::ISystemConfigure,
  ping_pong_sim::GazeboReturnSystem::ISystemPreUpdate,
  ping_pong_sim::GazeboReturnSystem::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(ping_pong_sim::GazeboReturnSystem, "ping_pong_sim::GazeboReturnSystem")
