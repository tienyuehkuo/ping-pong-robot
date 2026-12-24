#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include <gz/math/Helpers.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/physics/Events.hh>
#include <gz/transport/Node.hh>
#include <nlohmann/json.hpp>
#include "ball_aerodynamics.hh"
#include "ball_contact.hh"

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
      const std::shared_ptr<const sdf::Element> &_sdf, gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &_events) override
  {
    world = _entity;
    ballModel = FindModel(_ecm, "ball");
    if (ballModel == gz::sim::kNullEntity)
      throw std::runtime_error("world must contain model named ball");
    ball = gz::sim::Model(ballModel).LinkByName(_ecm, "ball");
    if (ball == gz::sim::kNullEntity)
      throw std::runtime_error("ball model needs a matching link");
    gz::sim::Link(ball).SetGravityEnabled(_ecm, false);
    gz::sim::Link(ball).EnableVelocityChecks(_ecm);
    aeroProfile = _sdf->HasElement("aerodynamics_profile") ?
        _sdf->Get<std::string>("aerodynamics_profile") : "conti2026";
    aerodynamics = std::make_unique<BallAerodynamics>(aeroProfile);
    const auto tableModel = FindModel(_ecm, "table");
    const auto tableLink = gz::sim::Model(tableModel).LinkByName(_ecm, "top");
    _ecm.Each<gz::sim::components::Collision, gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity &_collision, const auto *, const auto *_parent)
      {
        if (_parent->Data() == ball) ballCollision = _collision;
        if (_parent->Data() == tableLink) tableCollisions.insert(_collision);
        const auto name = _ecm.Component<gz::sim::components::Name>(_parent->Data());
        if (name && name->Data() == "racket") racketCollisions.insert(_collision);
        return true;
      });
    if (ballCollision == gz::sim::kNullEntity || tableCollisions.empty())
      throw std::runtime_error("ball and table collision entities are required");
    _ecm.CreateComponent(ballCollision,
        gz::sim::components::EnableContactSurfaceCustomization(true));
    contactConnection = _events.Connect<gz::sim::events::CollectContactSurfaceProperties>(
      [this](const auto &_a, const auto &_b, const auto &_point, const auto &,
          const auto &_normal, const auto &, size_t, auto &_params)
      {
        CustomizeContact(_a, _b, _point, _normal, _params);
      });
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
    auto link = gz::sim::Link(ball);
    if (pendingReset) {
      link.SetLinearVelocity(_ecm, Vector3d::Zero);
      link.SetAngularVelocity(_ecm, Vector3d::Zero);
      link.SetGravityEnabled(_ecm, false);
      gz::sim::Model(ballModel).SetWorldPoseCmd(_ecm, resetBall);
      pendingReset = false;
      launched = false;
      diagnosticUntil = -1;
      contactEpisodes.clear();
      contactCallbacks = 0;
      continuationSteps = 0;
      status = "reset";
    }
    if (pendingLaunch) {
      gz::sim::Model(ballModel).SetWorldPoseCmd(_ecm, launchPose);
      link.SetGravityEnabled(_ecm, true);
      link.SetLinearVelocity(_ecm, launchVelocity);
      link.SetAngularVelocity(_ecm, launchSpin);
      pendingLaunch = false;
      launched = true;
      diagnosticUntil = diagnosticLaunch ? now + 2.5 : -1;
      contactEpisodes.clear();
      contactCallbacks = 0;
      continuationSteps = 0;
      latestContact = Json::object();
      status = "launched";
    }
    incomingVelocity = link.WorldLinearVelocity(_ecm).value_or(Vector3d::Zero);
    incomingSpin = link.WorldAngularVelocity(_ecm).value_or(Vector3d::Zero);
    if (launched) ApplyAerodynamics(_ecm);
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
      out["physics"] = Json{{"engine", "dartsim"}, {"aerodynamics_profile", aeroProfile},
        {"aerodynamics_regime", aeroRegime},
        {"provisional_aerodynamics_continuation", aeroContinuation},
        {"aerodynamics_continuation_steps", continuationSteps},
        {"native_contact_callbacks", contactCallbacks}, {"latest_contact", latestContact},
        {"contact_profile", "inaba2017-plastic-with-reference-continuation"}};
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

  private: void ApplyAerodynamics(gz::sim::EntityComponentManager &_ecm)
  {
    const auto wrench = aerodynamics->Wrench(incomingVelocity, incomingSpin);
    aeroRegime = wrench.regime;
    aeroContinuation = wrench.provisionalContinuation;
    if (aeroContinuation) ++continuationSteps;
    gz::sim::Link(ball).AddWorldWrench(_ecm, wrench.force, wrench.torque);
  }

  private: using SurfaceParams = gz::physics::SetContactPropertiesCallbackFeature::
      ContactSurfaceParams<gz::physics::FeaturePolicy3d>;

  private: void CustomizeContact(gz::sim::Entity _a, gz::sim::Entity _b,
      const Vector3d &_point, const std::optional<Vector3d> &_normal, SurfaceParams &_params)
  {
    if (_a != ballCollision && _b != ballCollision) return;
    const auto other = _a == ballCollision ? _b : _a;
    const bool table = tableCollisions.count(other) != 0;
    if (!table && !racketCollisions.count(other)) return;
    std::lock_guard<std::mutex> lock(mutex);
    auto entry = contactEpisodes.find(other);
    if (entry == contactEpisodes.end() || simTime-entry->second.lastTime > 0.02 ||
        simTime < entry->second.lastTime)
    {
      auto parameters = contactLaw.Reference(table ?
          "table-reference: non-top contact" : "racket-reference: uncalibrated rigid contact");
      if (table && _normal && std::abs(_normal->Z()) > 0.95 &&
          std::abs(_point.Z()-0.76) < 0.01)
        parameters = contactLaw.Table(incomingVelocity, incomingSpin);
      contactEpisodes.insert_or_assign(other, ContactEpisode{parameters, simTime});
      entry = contactEpisodes.find(other);
    }
    entry->second.lastTime = simTime;
    const auto &p = entry->second.parameters;
    _params.restitutionCoeff = p.restitution;
    _params.frictionCoeff = p.friction;
    _params.secondaryFrictionCoeff = p.friction;
    ++contactCallbacks;
    latestContact = Json{{"surface", table ? "table" : "racket"},
        {"time_s", simTime}, {"restitution", p.restitution},
        {"friction", p.friction}, {"empirical", p.empirical}, {"regime", p.regime}};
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
  private: double simTime{0};
  private: double lastTelemetryTime{-1};
  private: double diagnosticUntil{-1};
  private: bool diagnosticLaunch{false};
  private: gz::sim::Entity ballCollision{gz::sim::kNullEntity};
  private: std::unordered_set<gz::sim::Entity> tableCollisions, racketCollisions;
  private: gz::common::ConnectionPtr contactConnection;
  private: BallContact contactLaw;
  private: std::unique_ptr<BallAerodynamics> aerodynamics;
  private: std::string aeroProfile{"conti2026"}, aeroRegime{"parked"};
  private: bool aeroContinuation{false};
  private: size_t continuationSteps{0}, contactCallbacks{0};
  private: Json latestContact = Json::object();
  private: Vector3d incomingVelocity, incomingSpin;
  private: struct ContactEpisode { BallContactParameters parameters; double lastTime; };
  private: std::unordered_map<gz::sim::Entity, ContactEpisode> contactEpisodes;
  private: int trial{-1};
  private: bool pendingLaunch{false}, pendingReset{false}, launched{false};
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
