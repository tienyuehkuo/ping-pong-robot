#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include <gz/math/Helpers.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/AngularVelocityReset.hh>
#include <gz/sim/components/LinearVelocityReset.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <gz/transport/Node.hh>
#include <nlohmann/json.hpp>

namespace ping_pong_sim
{
// Lifecycle commands and evaluator telemetry only. Native Gazebo owns physics.
using Json = nlohmann::json;
using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;

class GazeboReturnSystem final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
  public: void Configure(const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf, gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &) override
  {
    if (_sdf->HasElement("aerodynamics_profile"))
      throw std::runtime_error("custom aerodynamic profiles were removed: Gazebo is native-only");
    world = _entity;
    ballModel = FindModel(_ecm, "ball");
    if (ballModel == gz::sim::kNullEntity)
      throw std::runtime_error("world must contain model named ball");
    ball = gz::sim::Model(ballModel).LinkByName(_ecm, "ball");
    if (ball == gz::sim::kNullEntity)
      throw std::runtime_error("ball model needs a matching link");
    gz::sim::Link(ball).SetGravityEnabled(_ecm, false);
    gz::sim::Link(ball).EnableVelocityChecks(_ecm);
    telemetry = node.Advertise<gz::msgs::StringMsg>("/ping_pong/telemetry");
    node.Subscribe("/ping_pong/command", &GazeboReturnSystem::OnCommand, this);
    status = "ready";
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const double now = std::chrono::duration<double>(_info.simTime).count();
    std::lock_guard<std::mutex> lock(mutex);
    auto link = gz::sim::Link(ball);
    if (pendingReset) {
      _ecm.SetComponentData<gz::sim::components::WorldLinearVelocityReset>(ball, Vector3d::Zero);
      _ecm.SetComponentData<gz::sim::components::WorldAngularVelocityReset>(ball, Vector3d::Zero);
      link.SetGravityEnabled(_ecm, false);
      gz::sim::Model(ballModel).SetWorldPoseCmd(_ecm, resetBall);
      pendingReset = false;
      preparingLaunch = false;
      diagnosticUntil = -1;
      status = "reset";
    }
    if (pendingLaunch) {
      // Jetty retains/reapplies WorldPoseCmd for another physics update.
      // Keep the ball stationary until native Physics retires that command;
      // reposing an already-spinning free body changes its world velocity.
      link.SetGravityEnabled(_ecm, false);
      _ecm.SetComponentData<gz::sim::components::WorldLinearVelocityReset>(ball, Vector3d::Zero);
      _ecm.SetComponentData<gz::sim::components::WorldAngularVelocityReset>(ball, Vector3d::Zero);
      gz::sim::Model(ballModel).SetWorldPoseCmd(_ecm, launchPose);
      pendingLaunch = false;
      preparingLaunch = true;
      diagnosticUntil = -1;
      status = "launch_preparing";
      return;
    }
    if (preparingLaunch &&
        _ecm.Component<gz::sim::components::WorldPoseCmd>(ballModel) == nullptr) {
      // One-shot world-frame initialization, independent of prior ball rotation.
      // After release the engine alone integrates flight and contacts.
      link.SetGravityEnabled(_ecm, true);
      _ecm.SetComponentData<gz::sim::components::WorldLinearVelocityReset>(ball, launchVelocity);
      _ecm.SetComponentData<gz::sim::components::WorldAngularVelocityReset>(ball, launchSpin);
      preparingLaunch = false;
      diagnosticUntil = diagnosticLaunch ? now + 2.5 : -1;
      status = "launched";
    }
  }

  public: void PostUpdate(const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm) override
  {
    const double now = std::chrono::duration<double>(_info.simTime).count();
    const double period = now <= diagnosticUntil ? 0.001 : 0.016;
    if (now >= lastTelemetryTime && now - lastTelemetryTime < period - 1e-9) return;
    lastTelemetryTime = now;
    const auto ballPose = gz::sim::Link(ball).WorldPose(_ecm);
    if (!ballPose) return;
    Json out;
    out["time_s"] = std::chrono::duration<double>(_info.simTime).count();
    out["ball_position"] = Vector(ballPose->Pos());
    out["ball_velocity"] = Vector(
      gz::sim::Link(ball).WorldLinearVelocity(_ecm).value_or(Vector3d::Zero));
    out["ball_spin"] = Vector(
      gz::sim::Link(ball).WorldAngularVelocity(_ecm).value_or(Vector3d::Zero));
    {
      std::lock_guard<std::mutex> lock(mutex);
      out["trial"] = trial;
      out["plugin_status"] = status;
      out["physics"] = Json{{"engine", "dartsim"},
        {"contact_profile", "sdf-materials"},
        {"aerodynamics_profile", "none-native-only"}};
    }
    gz::msgs::StringMsg message;
    message.set_data(out.dump());
    telemetry.Publish(message);
  }

  private: gz::sim::Entity FindModel(gz::sim::EntityComponentManager &_ecm,
      const std::string &_name)
  {
    gz::sim::Entity result = gz::sim::kNullEntity;
    _ecm.Each<gz::sim::components::Name, gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity &_entity, const gz::sim::components::Name *_n,
          const gz::sim::components::ParentEntity *_parent) {
        if (_n->Data() == _name && _parent->Data() == world &&
            gz::sim::Model(_entity).Valid(_ecm)) result = _entity;
        return true;
      });
    return result;
  }

  private: static Json Vector(const Vector3d &_v)
  { return Json::array({_v.X(), _v.Y(), _v.Z()}); }

  private: static Vector3d ReadVector(const Json &_j)
  {
    if (!_j.is_array() || _j.size() != 3)
      throw std::runtime_error("expected finite 3-vector");
    for (const auto &v : _j)
      if (!v.is_number() || !std::isfinite(v.get<double>()))
        throw std::runtime_error("expected finite 3-vector");
    return {_j[0], _j[1], _j[2]};
  }

  private: void OnCommand(const gz::msgs::StringMsg &_msg)
  {
    std::lock_guard<std::mutex> lock(mutex);
    try {
      const Json j=Json::parse(_msg.data());
      const std::string action=j.at("action").get<std::string>();
      if (action == "reset") {
        pendingReset=true;
        pendingLaunch=false;
        trial=-1;
        status="reset_accepted";
        return;
      }
      if (action != "launch")
        throw std::runtime_error("only ball launch and reset are accepted here");
      if (!j.at("trial").is_number_integer())
        throw std::runtime_error("integer trial required");
      const int requested=j.at("trial").get<int>();
      if (requested < 0) throw std::runtime_error("invalid trial");
      launchPose={ReadVector(j.at("position")), Quaterniond::Identity};
      launchVelocity=ReadVector(j.at("velocity"));
      launchSpin=ReadVector(j.at("spin"));
      diagnosticLaunch = j.value("diagnostic", false);
      if (launchPose.Pos().Length()>100 || launchVelocity.Length()>100 ||
          launchSpin.Length()>10000)
        throw std::runtime_error("launch state out of bounds");
      trial=requested;
      pendingLaunch=true;
      pendingReset=false;
      status="launch_accepted";
    } catch (const std::exception &e) {
      status=std::string("rejected: ")+e.what();
    }
  }

  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher telemetry;
  private: gz::sim::Entity world{gz::sim::kNullEntity};
  private: gz::sim::Entity ballModel{gz::sim::kNullEntity};
  private: gz::sim::Entity ball{gz::sim::kNullEntity};
  private: std::mutex mutex;
  private: double lastTelemetryTime{-1};
  private: double diagnosticUntil{-1};
  private: bool diagnosticLaunch{false};
  private: int trial{-1};
  private: bool pendingLaunch{false}, pendingReset{false}, preparingLaunch{false};
  private: std::string status{"starting"};
  private: Pose3d resetBall{-1.1,0,0.02,0,0,0}, launchPose;
  private: Vector3d launchVelocity, launchSpin;
};
}

GZ_ADD_PLUGIN(ping_pong_sim::GazeboReturnSystem, gz::sim::System,
  ping_pong_sim::GazeboReturnSystem::ISystemConfigure,
  ping_pong_sim::GazeboReturnSystem::ISystemPreUpdate,
  ping_pong_sim::GazeboReturnSystem::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(ping_pong_sim::GazeboReturnSystem, "ping_pong_sim::GazeboReturnSystem")
