#include "sim/simulation.hpp"

// Jolt.h comes first: it sets up the configuration the other headers rely on.
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>

namespace sim {
namespace {

double validated_step_size(double step_size) {
  if (!(step_size > 0.0)) {
    throw std::invalid_argument{"step size must be positive"};
  }
  return step_size;
}

// SplitMix64's mixing function: nearby inputs give unrelated outputs, so vehicles'
// noise doesn't correlate with their index or the seed.
std::uint64_t mix(std::uint64_t x) {
  x += 0x9e3779b97f4a7c15;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9;
  x = (x ^ (x >> 27)) * 0x94d049bb133111eb;
  return x ^ (x >> 31);
}

// Jolt's frame is the world frame: x north, y east, z down.
JPH::Vec3 to_jolt(const Vec3& v) {
  return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
JPH::RVec3 to_jolt_position(const Vec3& v) { return {v.x, v.y, v.z}; }
JPH::Quat to_jolt(const Quat& q) {
  return {static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z), static_cast<float>(q.w)};
}
Vec3 from_jolt(JPH::Vec3Arg v) { return {v.GetX(), v.GetY(), v.GetZ()}; }
Vec3 from_jolt(JPH::RVec3Arg v) { return {v.GetX(), v.GetY(), v.GetZ()}; }
Quat from_jolt(JPH::QuatArg q) { return normalized(Quat{q.GetW(), q.GetX(), q.GetY(), q.GetZ()}); }

// Jolt keeps its type registry in globals, set up once for the whole program.
void register_jolt() {
  static const bool registered = [] {
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();
    return true;
  }();
  (void)registered;
}

// Object layers: what never moves, and what does. Still things don't collide with
// each other.
namespace layers {
constexpr JPH::ObjectLayer still = 0;
constexpr JPH::ObjectLayer moving = 1;
constexpr JPH::uint count = 2;
}  // namespace layers

// The broad phase keeps the same two groups.
class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
 public:
  JPH::uint GetNumBroadPhaseLayers() const override { return layers::count; }
  JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
    return JPH::BroadPhaseLayer{static_cast<JPH::BroadPhaseLayer::Type>(layer)};
  }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
    return layer.GetValue() == layers::still ? "still" : "moving";
  }
#endif
};

class ObjectVsBroadPhaseFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
 public:
  bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad_phase_layer) const override {
    return layer == layers::moving || broad_phase_layer.GetValue() == layers::moving;
  }
};

class ObjectPairFilter final : public JPH::ObjectLayerPairFilter {
 public:
  bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
    return a == layers::moving || b == layers::moving;
  }
};

// Notes which bodies something holds up: those it pushes upwards, within 45° of
// vertical, at a contact they actually touch (not one Jolt only expects soon).
class SupportListener final : public JPH::ContactListener {
 public:
  void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
                      JPH::ContactSettings&) override {
    record(body1, body2, manifold);
  }
  void OnContactPersisted(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
                          JPH::ContactSettings&) override {
    record(body1, body2, manifold);
  }

  [[nodiscard]] bool supported(JPH::BodyID body) const { return supported_.contains(body.GetIndexAndSequenceNumber()); }
  void clear() { supported_.clear(); }

 private:
  void record(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold) {
    constexpr float touch_tolerance = 0.001f;  // m
    constexpr float support_cosine = std::numbers::sqrt2_v<float> / 2.0f;
    if (manifold.mPenetrationDepth < -touch_tolerance) {
      return;
    }
    // The normal is the way to push body 2 out of body 1. Up is -z.
    const float down = manifold.mWorldSpaceNormal.GetZ();
    if (down < -support_cosine) {
      supported_.insert(body2.GetID().GetIndexAndSequenceNumber());
    } else if (down > support_cosine) {
      supported_.insert(body1.GetID().GetIndexAndSequenceNumber());
    }
  }

  std::unordered_set<std::uint32_t> supported_;
};

// Jolt's collision shapes are rounded by a convex radius, which must fit inside
// them. Thin parts get a small one.
constexpr float convex_radius = 0.001f;  // m

// The shape the vehicle collides with: its FrameGeometry. The body's origin is
// its center of mass, as for VehicleState::position.
JPH::RefConst<JPH::Shape> make_vehicle_shape(const MultirotorModel& model) {
  const FrameGeometry& geometry = model.geometry;
  JPH::StaticCompoundShapeSettings compound;
  compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(),
                    new JPH::BoxShape{to_jolt(geometry.hub_half_extents), convex_radius});

  constexpr float disc_half_thickness = 0.002f;  // m
  // Jolt's cylinders stand along y; this lays them flat, along body z.
  const JPH::Quat flat = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f * std::numbers::pi_v<float>);
  for (const Rotor& rotor : model.rotors) {
    const Vec3& p = rotor.position;
    const double reach = std::hypot(p.x, p.y);
    const auto arm_yaw = static_cast<float>(std::atan2(p.y, p.x));
    compound.AddShape(to_jolt(0.5 * p), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), arm_yaw),
                      new JPH::BoxShape{to_jolt(Vec3{0.5 * reach, geometry.arm_half_width, geometry.arm_half_width}),
                                        convex_radius});
    compound.AddShape(to_jolt(p + Vec3{0.0, 0.0, -geometry.propeller_height}), flat,
                      new JPH::CylinderShape{disc_half_thickness,
                                             static_cast<float>(model.propulsion.propeller_radius), convex_radius});
  }

  const JPH::ShapeSettings::ShapeResult parts = compound.Create();
  if (parts.HasError()) {
    throw std::invalid_argument{std::string{"impossible vehicle shape: "} + parts.GetError().c_str()};
  }
  // Jolt puts the origin at the center of mass of the shapes' volume. Move it back
  // to the model's center of mass.
  const JPH::RefConst<JPH::Shape> shape = parts.Get();
  JPH::OffsetCenterOfMassShapeSettings centered{-shape->GetCenterOfMass(), shape};
  return centered.Create().Get();
}

}  // namespace

// Jolt's world: the ground and one body per vehicle.
struct Simulation::Physics {
  static constexpr JPH::uint max_bodies = 4096;
  static constexpr JPH::uint max_body_pairs = 16384;
  static constexpr JPH::uint max_contact_constraints = 16384;
  static constexpr float friction = 0.7f;

  Physics() {
    system.Init(max_bodies, 0, max_body_pairs, max_contact_constraints, broad_phase_layers, object_vs_broad_phase,
                object_pairs);
    system.SetGravity({0.0f, 0.0f, static_cast<float>(gravity)});
    system.SetContactListener(&support);

    // Small vehicles: let them sink into what they touch by 5 mm at most, instead
    // of Jolt's default of 2 cm. Much less, and thin parts resting on each other
    // (one vehicle's arms on another's propellers) jitter.
    JPH::PhysicsSettings settings = system.GetPhysicsSettings();
    settings.mPenetrationSlop = 0.005f;
    system.SetPhysicsSettings(settings);

    // The ground is the plane z = 0, solid below (+z).
    JPH::BodyCreationSettings ground{new JPH::PlaneShape{JPH::Plane{JPH::Vec3{0.0f, 0.0f, -1.0f}, 0.0f}},
                                     JPH::RVec3::sZero(), JPH::Quat::sIdentity(), JPH::EMotionType::Static,
                                     layers::still};
    ground.mFriction = friction;
    bodies().CreateAndAddBody(ground, JPH::EActivation::DontActivate);
  }

  JPH::BodyInterface& bodies() { return system.GetBodyInterfaceNoLock(); }

  BroadPhaseLayers broad_phase_layers;
  ObjectVsBroadPhaseFilter object_vs_broad_phase;
  ObjectPairFilter object_pairs;
  SupportListener support;
  // Everything happens on the calling thread, which keeps runs reproducible.
  JPH::JobSystemSingleThreaded jobs{JPH::cMaxPhysicsJobs};
  JPH::TempAllocatorImplWithMallocFallback temp_allocator{1024 * 1024};
  JPH::PhysicsSystem system;
};

Vehicle::Vehicle(MultirotorModel model, const VehicleState& initial_state, double step_size,
                 std::uint64_t seed)
    : model_{std::move(model)},
      initial_state_{initial_state},
      step_size_{step_size},
      seed_{seed},
      state_{initial_state},
      sensors_{model_.sensors, step_size_, seed_} {
  if (model_.rotors.empty() || model_.rotors.size() > max_rotors) {
    throw std::invalid_argument{"model must have between 1 and max_rotors rotors"};
  }
}

void Vehicle::reset() {
  state_ = initial_state_;
  commands_ = {};
  sensors_.reset(seed_);
  sensors_.sample(state_, 0);
}

Vehicle::Wrench Vehicle::update_forces() {
  const double dt = step_size_;
  const BodyParams& body = model_.body;
  const PropulsionParams& propulsion = model_.propulsion;

  // Motors follow their speed command with a first-order lag (discretized exactly),
  // and each rotor's thrust and drag torque scale with its speed squared.
  const double motor_blend = 1.0 - std::exp(-dt / propulsion.motor_time_constant);
  Vec3 force_body;
  Vec3 torque_body;
  for (std::size_t i = 0; i < model_.rotors.size(); ++i) {
    const Rotor& rotor = model_.rotors[i];
    double& speed = state_.rotor_speeds[i];
    const double target_speed = std::clamp(commands_[i], 0.0, 1.0) * propulsion.max_rotor_speed;
    speed += (target_speed - speed) * motor_blend;

    const double thrust = propulsion.thrust_coefficient * speed * speed;
    const Vec3 rotor_force{0.0, 0.0, -thrust};  // Along body up.
    force_body += rotor_force;
    torque_body += cross(rotor.position, rotor_force);
    // The drag on the propeller reacts on the body, against the direction of spin.
    torque_body.z -= rotor.spin * propulsion.torque_coefficient * speed * speed;
  }
  torque_body -= body.angular_drag * state_.angular_velocity;

  // Gravity and the gyroscopic torque are Jolt's to apply.
  return {
      .force = rotate(state_.attitude, force_body) - body.linear_drag * state_.velocity,
      .torque = rotate(state_.attitude, torque_body),
  };
}

Simulation::Simulation(double step_size, std::uint64_t seed)
    : step_size_{validated_step_size(step_size)}, seed_{seed} {
  register_jolt();
  physics_ = std::make_unique<Physics>();
}

Simulation::~Simulation() = default;
Simulation::Simulation(Simulation&&) noexcept = default;
Simulation& Simulation::operator=(Simulation&&) noexcept = default;

std::size_t Simulation::add_vehicle(MultirotorModel model, const VehicleState& initial_state) {
  Vehicle vehicle{std::move(model), initial_state, step_size_, mix(seed_ ^ mix(vehicles_added_))};
  add_body(vehicle);
  ++vehicles_added_;
  vehicle.sensors_.sample(vehicle.state_, 0);
  vehicles_.push_back(std::move(vehicle));
  return vehicles_.size() - 1;
}

// Creates the vehicle's body in its initial state, lifting it onto the ground if
// it was placed in it.
void Simulation::add_body(Vehicle& vehicle) {
  const JPH::RefConst<JPH::Shape> shape = make_vehicle_shape(vehicle.model_);
  VehicleState& initial = vehicle.initial_state_;
  // How far the shape reaches below its center of mass. Jolt bounds a rotated
  // compound loosely, so a tilted vehicle may rest slightly above the ground.
  const double reach_down =
      shape->GetWorldSpaceBounds(JPH::Mat44::sRotation(to_jolt(initial.attitude)), JPH::Vec3::sOne()).mMax.GetZ();
  initial.position.z = std::min(initial.position.z, -reach_down);
  constexpr double resting_tolerance = 1e-6;  // m
  initial.on_ground = initial.position.z >= -reach_down - resting_tolerance;

  const BodyParams& params = vehicle.model_.body;
  JPH::BodyCreationSettings body{shape, to_jolt_position(initial.position), to_jolt(initial.attitude),
                                 JPH::EMotionType::Dynamic, layers::moving};
  body.mLinearVelocity = to_jolt(initial.velocity);
  body.mAngularVelocity = to_jolt(rotate(initial.attitude, initial.angular_velocity));
  body.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
  body.mMassPropertiesOverride.mMass = static_cast<float>(params.mass);
  body.mMassPropertiesOverride.mInertia = JPH::Mat44::sScale(to_jolt(params.inertia));
  body.mApplyGyroscopicForce = true;
  // Drag is part of the vehicle model instead.
  body.mLinearDamping = 0.0f;
  body.mAngularDamping = 0.0f;
  body.mMaxAngularVelocity = 1000.0f;  // rad/s, far beyond Jolt's default of 47.
  body.mFriction = Physics::friction;
  body.mAllowSleeping = false;
  // Sweeps fast vehicles so they don't pass through thin things between steps.
  body.mMotionQuality = JPH::EMotionQuality::LinearCast;

  const JPH::BodyID id = physics_->bodies().CreateAndAddBody(body, JPH::EActivation::Activate);
  if (id.IsInvalid()) {
    throw std::length_error{"too many bodies in the simulation"};
  }
  vehicle.body_ = id.GetIndexAndSequenceNumber();
  vehicle.state_ = initial;
}

void Simulation::remove_vehicle(std::size_t vehicle) {
  const JPH::BodyID id{vehicles_.at(vehicle).body_};
  physics_->bodies().RemoveBody(id);
  physics_->bodies().DestroyBody(id);
  vehicles_.erase(vehicles_.begin() + static_cast<std::ptrdiff_t>(vehicle));
}

void Simulation::set_motor_commands(std::size_t vehicle, const MotorCommands& commands) {
  vehicles_.at(vehicle).commands_ = commands;
}

void Simulation::step() {
  ++steps_;
  JPH::BodyInterface& bodies = physics_->bodies();
  for (Vehicle& vehicle : vehicles_) {
    const Vehicle::Wrench wrench = vehicle.update_forces();
    const JPH::BodyID id{vehicle.body_};
    bodies.AddForce(id, to_jolt(wrench.force));
    bodies.AddTorque(id, to_jolt(wrench.torque));
  }

  physics_->support.clear();
  const JPH::EPhysicsUpdateError error =
      physics_->system.Update(static_cast<float>(step_size_), 1, &physics_->temp_allocator, &physics_->jobs);
  if (error != JPH::EPhysicsUpdateError::None) {
    throw std::runtime_error{"the physics ran out of room for contacts"};
  }

  for (Vehicle& vehicle : vehicles_) {
    const JPH::BodyID id{vehicle.body_};
    VehicleState& state = vehicle.state_;
    const Vec3 previous_velocity = state.velocity;
    state.position = from_jolt(bodies.GetCenterOfMassPosition(id));
    state.velocity = from_jolt(bodies.GetLinearVelocity(id));
    state.attitude = from_jolt(bodies.GetRotation(id));
    state.angular_velocity = rotate(conjugate(state.attitude), from_jolt(bodies.GetAngularVelocity(id)));
    state.acceleration = (state.velocity - previous_velocity) / step_size_;
    state.on_ground = physics_->support.supported(id);
    vehicle.sensors_.sample(state, steps_);
  }
}

// Builds the physics afresh, so no contact from before carries over.
void Simulation::reset() {
  steps_ = 0;
  physics_ = std::make_unique<Physics>();
  for (Vehicle& vehicle : vehicles_) {
    add_body(vehicle);
    vehicle.reset();
  }
}

}  // namespace sim
