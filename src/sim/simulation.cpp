#include "sim/simulation.hpp"

// Jolt.h comes first: it sets up the configuration the other headers rely on.
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <array>
#include <format>
#include <span>
#include <cmath>
#include <limits>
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

// FNV-1a: a name's own number, the same on every run and platform.
std::uint64_t name_hash(std::string_view name) {
  std::uint64_t h = 0xcbf29ce484222325;
  for (const char c : name) {
    h = (h ^ static_cast<unsigned char>(c)) * 0x100000001b3;
  }
  return h;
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

// Object layers: what never moves (the ground, terrain and fixed obstacles), and
// what does (vehicles and pushable obstacles). Still things don't collide with each
// other.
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

// Jolt's cylinders stand along y; this stands them along z.
JPH::Quat along_z() { return JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f * std::numbers::pi_v<float>); }

// Jolt's collision shapes are rounded by a convex radius, which must fit inside
// them. Thin parts get a small one.
constexpr float convex_radius = 0.001f;  // m

// The shape the vehicle collides with: its FrameGeometry. The body's origin is
// its center of mass, as for VehicleState::position.
JPH::RefConst<JPH::Shape> make_vehicle_shape(const MultirotorModel& model) {
  JPH::StaticCompoundShapeSettings compound;
  for (const CollisionShape& part : model.collision) {
    const JPH::Quat rotation = to_jolt(part.rotation);
    const Vec3 half = 0.5 * part.size;
    switch (part.kind) {
      case ShapeKind::box:
        compound.AddShape(to_jolt(part.position), rotation,
                          new JPH::BoxShape{to_jolt(half), std::min(convex_radius, static_cast<float>(
                                                                                       std::min({half.x, half.y, half.z})))});
        break;
      case ShapeKind::cylinder:
        compound.AddShape(to_jolt(part.position), rotation * along_z(),
                          new JPH::CylinderShape{static_cast<float>(half.z), static_cast<float>(half.x),
                                                 std::min(convex_radius, static_cast<float>(std::min(half.x, half.z)))});
        break;
    }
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

void validate(const ObstacleGeometry& obstacle) {
  const Vec3& size = obstacle.size;
  const bool positive = size.x > 0.0 && size.z > 0.0 && (obstacle.shape == ObstacleShape::cylinder || size.y > 0.0);
  if (!is_finite(obstacle.position) || !is_finite(size) || !std::isfinite(obstacle.yaw) || !positive) {
    throw std::invalid_argument{"an obstacle's position, size and yaw must be finite, and its size positive"};
  }
  if (!(obstacle.mass >= 0.0) || !std::isfinite(obstacle.mass)) {
    throw std::invalid_argument{"an obstacle's mass must be finite, and 0 or more"};
  }
}

void validate(const TerrainGeometry& terrain) {
  const auto valid_count = [](std::size_t count) { return count >= 2 && count <= max_terrain_samples; };
  if (!valid_count(terrain.rows) || !valid_count(terrain.columns)) {
    throw std::invalid_argument{std::format("terrain needs 2 to {} rows and columns of heights", max_terrain_samples)};
  }
  if (terrain.heights.size() != terrain.rows * terrain.columns) {
    throw std::invalid_argument{"terrain needs a height for every row and column"};
  }
  if (!std::ranges::all_of(terrain.heights, [](double height) { return std::isfinite(height) && height >= 0.0; })) {
    throw std::invalid_argument{"terrain heights must be finite, and 0 or more: terrain lies on the ground"};
  }
  if (!(terrain.length > 0.0) || !(terrain.width > 0.0) || !std::isfinite(terrain.length) ||
      !std::isfinite(terrain.width) || !std::isfinite(terrain.north) || !std::isfinite(terrain.east)) {
    throw std::invalid_argument{"terrain's size and center must be finite, and its size positive"};
  }
}

// The obstacle's shape, centered on the body's origin, and where that origin is.
struct PlacedShape {
  JPH::RefConst<JPH::Shape> shape;
  JPH::RVec3 position;
  JPH::Quat rotation;
};

PlacedShape make_obstacle_shape(const ObstacleGeometry& obstacle) {
  const Vec3& size = obstacle.size;
  Vec3 base = obstacle.position;
  if (obstacle.mass > 0.0) {
    // A pushable obstacle placed below the ground would be flung out of it.
    base.z = std::min(base.z, 0.0);
  }
  const JPH::RVec3 center = to_jolt_position(base + Vec3{0.0, 0.0, -0.5 * size.z});  // Up is -z.
  const JPH::Quat heading = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), static_cast<float>(obstacle.yaw));
  // The rounding must fit inside the shape; Jolt's default suits all but thin ones.
  const auto rounding = [](double smallest_half_extent) {
    return std::min(JPH::cDefaultConvexRadius, static_cast<float>(smallest_half_extent));
  };
  switch (obstacle.shape) {
    case ObstacleShape::box: {
      const Vec3 half = 0.5 * size;
      return {new JPH::BoxShape{to_jolt(half), rounding(std::min({half.x, half.y, half.z}))}, center, heading};
    }
    case ObstacleShape::cylinder: {
      const double half_height = 0.5 * size.z;
      const double radius = 0.5 * size.x;
      return {new JPH::CylinderShape{static_cast<float>(half_height), static_cast<float>(radius),
                                     rounding(std::min(half_height, radius))},
              center, heading * along_z()};
    }
  }
  throw std::invalid_argument{"unknown obstacle shape"};
}

// The rotation from the obstacle's own frame (x along its heading, z down) to its
// body's: cylinders are turned to stand along z.
JPH::Quat shape_alignment(ObstacleShape shape) {
  return shape == ObstacleShape::cylinder ? along_z() : JPH::Quat::sIdentity();
}

// Jolt's height fields are grids in their local x-z plane, heights along y, with
// sample (x, y) at (x, height, y) times the scale. Turned so that local x points
// north, y up and z east, x counts samples north from the south edge and y east
// from the west edge. A height field must be square, so a grid that isn't is
// padded with samples that have no collision.
PlacedShape make_terrain_shape(const TerrainGeometry& terrain) {
  // At least two of Jolt's blocks of two samples.
  const std::size_t count = std::max<std::size_t>({terrain.rows, terrain.columns, 4});
  std::vector<float> samples(count * count, JPH::HeightFieldShapeConstants::cNoCollisionValue);
  for (std::size_t row = 0; row < terrain.rows; ++row) {
    const std::size_t x = terrain.rows - 1 - row;
    for (std::size_t column = 0; column < terrain.columns; ++column) {
      samples[column * count + x] = static_cast<float>(terrain.height(row, column));
    }
  }
  const JPH::Vec3 scale{static_cast<float>(terrain.length / static_cast<double>(terrain.rows - 1)), 1.0f,
                        static_cast<float>(terrain.width / static_cast<double>(terrain.columns - 1))};
  JPH::HeightFieldShapeSettings settings{samples.data(), JPH::Vec3::sZero(), scale, static_cast<JPH::uint32>(count)};
  // Jolt compresses heights; with 16 bits they stay within a fraction of a
  // millimeter of the file's for any terrain a vehicle could fly over.
  settings.mBitsPerSample = 16;
  const JPH::ShapeSettings::ShapeResult shape = settings.Create();
  if (shape.HasError()) {
    throw std::invalid_argument{std::string{"impossible terrain: "} + shape.GetError().c_str()};
  }
  const JPH::RVec3 south_west{terrain.north - 0.5 * terrain.length, terrain.east - 0.5 * terrain.width, 0.0};
  return {shape.Get(), south_west, JPH::Quat::sRotation(JPH::Vec3::sAxisX(), -0.5f * std::numbers::pi_v<float>)};
}

// Accepts only the bodies it is given, but for one.
class OnlyBodiesFilter final : public JPH::BodyFilter {
 public:
  explicit OnlyBodiesFilter(std::span<const std::uint32_t> bodies, std::uint32_t except = JPH::BodyID::cInvalidBodyID)
      : bodies_{bodies}, except_{except} {}
  bool ShouldCollide(const JPH::BodyID& body) const override {
    const std::uint32_t id = body.GetIndexAndSequenceNumber();
    return id != except_ && std::ranges::contains(bodies_, id);
  }

 private:
  std::span<const std::uint32_t> bodies_;
  std::uint32_t except_;
};

}  // namespace

// Jolt's world: the ground, one body per obstacle and one per vehicle.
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
    ground_body = bodies().CreateAndAddBody(ground, JPH::EActivation::DontActivate);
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
  JPH::BodyID ground_body;
  JPH::BodyID terrain_body;  // Invalid without terrain.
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
  sensors_.reset();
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

std::size_t Simulation::add_vehicle(MultirotorModel model, const VehicleState& initial_state, std::string_view name) {
  validate(model);
  // By name, so that a vehicle's noise doesn't depend on what else was added.
  const std::uint64_t noise = name.empty() ? mix(vehicles_added_) : mix(name_hash(name));
  Vehicle vehicle{std::move(model), initial_state, step_size_, mix(seed_ ^ noise)};
  add_body(vehicle);
  lift_out_of_obstacles(vehicle);
  ++vehicles_added_;
  vehicle.sensors_.update(vehicle.state_, 0);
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

// Lifts the vehicle onto anything it is inside, as add_body does onto the ground.
// Only its current state changes, not where a reset puts it, since the obstacle
// may not be there by then.
void Simulation::lift_out_of_obstacles(Vehicle& vehicle) {
  if (lift(vehicle.body_)) {
    VehicleState& state = vehicle.state_;
    state.position.z = physics_->bodies().GetCenterOfMassPosition(JPH::BodyID{vehicle.body_}).GetZ();
    state.on_ground = true;
  }
}

void Simulation::lift_out_of_obstacles(std::size_t obstacle) {
  if (obstacles_[obstacle].mass > 0.0) {
    (void)lift(obstacle_bodies_[obstacle]);
  }
}

// Pushable obstacles first, so that vehicles end up on top of them, and the
// latest placed first, so that it ends up on top of those placed before.
void Simulation::lift_obstacles() {
  for (std::size_t i = obstacles_.size(); i-- > 0;) {
    lift_out_of_obstacles(i);
  }
}

void Simulation::lift_everything() {
  lift_obstacles();
  for (Vehicle& vehicle : vehicles_) {
    lift_out_of_obstacles(vehicle);
  }
}

// Onto the terrain where the body would first touch it coming down from above,
// and onto the top of the bounds of any obstacle it is inside. Obstacles stand
// upright when placed, so the top of their bounds is their top, unless one was
// pushed over.
bool Simulation::lift(std::uint32_t body) {
  // Deeper than something resting on something else sinks into it.
  constexpr double overlap_tolerance = 0.01;  // m
  constexpr float clearance = 0.1f;           // m, above the terrain to come down from.
  constexpr int max_lifts = 16;               // Onto a stack of obstacles, one at a time.

  JPH::BodyInterface& bodies = physics_->bodies();
  const JPH::NarrowPhaseQuery& query = physics_->system.GetNarrowPhaseQuery();
  const JPH::BodyID id{body};
  const JPH::RefConst<JPH::Shape> shape = bodies.GetShape(id);
  const OnlyBodiesFilter obstacles{obstacle_bodies_, body};
  const JPH::BodyID terrain = physics_->terrain_body;
  const std::array<std::uint32_t, 1> terrain_bodies{terrain.GetIndexAndSequenceNumber()};
  const OnlyBodiesFilter only_terrain{terrain_bodies};
  bool moved = false;
  for (int lift = 0; lift < max_lifts; ++lift) {
    const JPH::RMat44 transform = bodies.GetCenterOfMassTransform(id);
    const double z = transform.GetTranslation().GetZ();
    const JPH::AABox bounds = shape->GetWorldSpaceBounds(transform, JPH::Vec3::sOne());
    double rest = std::numeric_limits<double>::infinity();  // Where its center of mass must go; up is -z.

    if (!terrain.IsInvalid()) {
      // From above the highest point of the terrain, straight down to where it is.
      const float terrain_top = bodies.GetTransformedShape(terrain).GetWorldSpaceBounds().mMin.GetZ();
      const float rise = bounds.mMax.GetZ() - terrain_top + clearance;
      if (rise > clearance) {
        const JPH::RMat44 start = transform.PostTranslated(JPH::RVec3{0.0, 0.0, -rise});
        const JPH::RShapeCast down{shape, JPH::Vec3::sOne(), start, JPH::Vec3{0.0f, 0.0f, rise}};
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hit;
        query.CastShape(down, JPH::ShapeCastSettings{}, start.GetTranslation(), hit, {}, {}, only_terrain);
        if (hit.HadHit()) {
          rest = std::min(rest, static_cast<double>(start.GetTranslation().GetZ()) +
                                    static_cast<double>(hit.mHit.mFraction * rise));
        }
      }
    }

    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
    query.CollideShape(shape, JPH::Vec3::sOne(), transform, JPH::CollideShapeSettings{}, transform.GetTranslation(),
                       hits, {}, {}, obstacles);
    // How far the body reaches below its center of mass.
    const double reach_down = static_cast<double>(bounds.mMax.GetZ()) - z;
    for (const JPH::CollideShapeResult& hit : hits.mHits) {
      if (hit.mPenetrationDepth > overlap_tolerance) {
        const double top = bodies.GetTransformedShape(hit.mBodyID2).GetWorldSpaceBounds().mMin.GetZ();
        rest = std::min(rest, top - reach_down);
      }
    }

    if (!(rest < z - overlap_tolerance)) {
      return moved;
    }
    bodies.SetPosition(id, bodies.GetPosition(id) + JPH::RVec3{0.0, 0.0, rest - z}, JPH::EActivation::Activate);
    moved = true;
  }
  return moved;
}

void Simulation::remove_vehicle(std::size_t vehicle) {
  remove_body(vehicles_.at(vehicle).body_);
  vehicles_.erase(vehicles_.begin() + static_cast<std::ptrdiff_t>(vehicle));
}

std::size_t Simulation::add_obstacle(const ObstacleGeometry& obstacle) {
  validate(obstacle);
  obstacle_bodies_.push_back(add_body(obstacle));
  obstacles_.push_back(obstacle);
  lift_everything();
  return obstacles_.size() - 1;
}

// Replaces the body: Jolt can move a static body, but not resize its shape, and a
// new body for a pushable one starts at rest.
void Simulation::set_obstacle(std::size_t obstacle, const ObstacleGeometry& geometry) {
  validate(geometry);
  std::uint32_t& body = obstacle_bodies_.at(obstacle);
  remove_body(body);
  body = add_body(geometry);
  obstacles_[obstacle] = geometry;
  lift_everything();
}

Pose Simulation::obstacle_pose(std::size_t obstacle) const {
  const ObstacleGeometry& geometry = obstacles_.at(obstacle);
  if (geometry.mass == 0.0) {
    return {.position = geometry.position, .attitude = from_euler({.yaw = geometry.yaw})};
  }
  const JPH::BodyInterface& bodies = physics_->system.GetBodyInterfaceNoLock();
  const JPH::BodyID id{obstacle_bodies_[obstacle]};
  const Quat attitude = from_jolt(bodies.GetRotation(id) * shape_alignment(geometry.shape).Conjugated());
  // The body's origin is the shape's center, half its height above its base.
  return {.position = from_jolt(bodies.GetPosition(id)) + rotate(attitude, Vec3{0.0, 0.0, 0.5 * geometry.size.z}),
          .attitude = attitude};
}

void Simulation::set_terrain(std::optional<TerrainGeometry> terrain) {
  if (terrain) {
    validate(*terrain);
  }
  if (!physics_->terrain_body.IsInvalid()) {
    remove_body(physics_->terrain_body.GetIndexAndSequenceNumber());
    physics_->terrain_body = {};
  }
  terrain_ = std::move(terrain);
  add_terrain_body();
  lift_everything();
}

void Simulation::add_terrain_body() {
  if (!terrain_) {
    return;
  }
  const PlacedShape placed = make_terrain_shape(*terrain_);
  JPH::BodyCreationSettings body{placed.shape, placed.position, placed.rotation, JPH::EMotionType::Static,
                                 layers::still};
  body.mFriction = Physics::friction;
  physics_->terrain_body = physics_->bodies().CreateAndAddBody(body, JPH::EActivation::DontActivate);
  if (physics_->terrain_body.IsInvalid()) {
    throw std::length_error{"too many bodies in the simulation"};
  }
}

void Simulation::remove_obstacle(std::size_t obstacle) {
  remove_body(obstacle_bodies_.at(obstacle));
  const auto offset = static_cast<std::ptrdiff_t>(obstacle);
  obstacle_bodies_.erase(obstacle_bodies_.begin() + offset);
  obstacles_.erase(obstacles_.begin() + offset);
}

std::uint32_t Simulation::add_body(const ObstacleGeometry& obstacle) {
  const PlacedShape placed = make_obstacle_shape(obstacle);
  const bool pushable = obstacle.mass > 0.0;
  JPH::BodyCreationSettings body{placed.shape, placed.position, placed.rotation,
                                 pushable ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static,
                                 pushable ? layers::moving : layers::still};
  body.mFriction = Physics::friction;
  if (pushable) {
    // Its inertia is the shape's at uniform density, scaled to its mass.
    body.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    body.mMassPropertiesOverride.mMass = static_cast<float>(obstacle.mass);
    // Swept like vehicles, so that a thin one falling or knocked hard doesn't pass
    // through what it hits between steps. Jolt's default damping stands in for
    // air drag, and it may sleep while nothing disturbs it.
    body.mMotionQuality = JPH::EMotionQuality::LinearCast;
  }
  const JPH::BodyID id = physics_->bodies().CreateAndAddBody(
      body, pushable ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
  if (id.IsInvalid()) {
    throw std::length_error{"too many bodies in the simulation"};
  }
  return id.GetIndexAndSequenceNumber();
}

// Wakes what touches the body, since Jolt leaves a pushable obstacle that has come
// to rest asleep, even in the air, until something moves it.
void Simulation::remove_body(std::uint32_t body) {
  constexpr float reach = 0.05f;  // m, around the body.
  JPH::BodyInterface& bodies = physics_->bodies();
  const JPH::BodyID id{body};
  JPH::AABox bounds = bodies.GetTransformedShape(id).GetWorldSpaceBounds();
  bounds.ExpandBy(JPH::Vec3::sReplicate(reach));
  bodies.RemoveBody(id);
  bodies.DestroyBody(id);
  bodies.ActivateBodiesInAABox(bounds, {}, {});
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
    vehicle.sensors_.update(state, steps_);
  }
}

// Builds the physics afresh, so no contact from before carries over, and pushable
// obstacles start again where they were placed.
void Simulation::reset() {
  steps_ = 0;
  physics_ = std::make_unique<Physics>();
  add_terrain_body();
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    obstacle_bodies_[i] = add_body(obstacles_[i]);
  }
  lift_obstacles();
  for (Vehicle& vehicle : vehicles_) {
    vehicle.reset();
    add_body(vehicle);
    lift_out_of_obstacles(vehicle);
    vehicle.sensors_.update(vehicle.state_, 0);
  }
}

}  // namespace sim
