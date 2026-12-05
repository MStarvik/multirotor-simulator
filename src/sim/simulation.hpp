#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "sim/math.hpp"
#include "sim/multirotor.hpp"
#include "sim/obstacle.hpp"
#include "sim/sensors.hpp"
#include "sim/terrain.hpp"
#include "sim/vehicle_state.hpp"

namespace sim {

// Normalized speed command per rotor, in [0, 1].
using MotorCommands = std::array<double, max_rotors>;

// One multirotor in a Simulation: its motors, the forces on it, and its sensors.
// The Simulation moves it as a rigid body.
class Vehicle {
 public:
  [[nodiscard]] const VehicleState& state() const { return state_; }
  // Its sensors, and the measurements they delivered at the current step.
  [[nodiscard]] const SensorSuite& sensors() const { return sensors_; }
  [[nodiscard]] const MultirotorModel& model() const { return model_; }

 private:
  friend class Simulation;

  Vehicle(MultirotorModel model, const VehicleState& initial_state, double step_size, std::uint64_t seed);

  // Advances the motors and returns the force and torque they and drag apply over
  // the next step, in the world frame.
  struct Wrench {
    Vec3 force;
    Vec3 torque;
  };
  Wrench update_forces();
  void reset();

  MultirotorModel model_;
  VehicleState initial_state_;
  double step_size_;
  std::uint64_t seed_;
  VehicleState state_;
  MotorCommands commands_{};
  SensorSuite sensors_;
  std::uint32_t body_ = 0;  // The physics body, while the Simulation has one for it.
};

// Any number of vehicles over the ground, advanced together in fixed steps.
// Vehicles collide with the ground and terrain, with obstacles and with each other.
// The ground is the plane z = 0 everywhere, and terrain lies on it.
//
// This is the whole simulation: it knows nothing about wall-clock time, threads,
// or rendering, so it runs identically headless, in a viewer, or in tests.
class Simulation {
 public:
  // The seed drives all sensor noise, so equal seeds and inputs give equal runs.
  // Each sensor gets its own noise, derived from the seed, its vehicle's name (or
  // without one, how many vehicles were added before it) and its own name.
  explicit Simulation(double step_size = 0.001, std::uint64_t seed = 1);
  ~Simulation();
  Simulation(Simulation&&) noexcept;
  Simulation& operator=(Simulation&&) noexcept;

  // Returns the new vehicle's index. Vehicles are numbered in the order they are
  // added; removing one moves those after it down by one. A vehicle placed lower
  // than it can rest on the ground is lifted onto it, so a height of 0 means
  // landed. Its on_ground is worked out, not taken from the initial state.
  std::size_t add_vehicle(MultirotorModel model, const VehicleState& initial_state = {}, std::string_view name = {});
  void remove_vehicle(std::size_t vehicle);

  // Obstacles are numbered like vehicles. Changing one moves or reshapes it in
  // place, and puts a pushable one at rest where it is now placed. Reset puts
  // pushed obstacles back where they were placed. A vehicle or pushable obstacle
  // found inside an obstacle or the terrain, when either is placed or on reset,
  // is lifted onto its top; a pushable obstacle placed below the ground, onto the
  // ground. All throw std::invalid_argument for a size that isn't positive, a
  // negative mass or anything that isn't finite.
  std::size_t add_obstacle(const ObstacleGeometry& obstacle);
  void set_obstacle(std::size_t obstacle, const ObstacleGeometry& geometry);
  void remove_obstacle(std::size_t obstacle);
  // Where the obstacle is now: the center of its base, and its attitude. A fixed
  // one is where it was placed.
  [[nodiscard]] Pose obstacle_pose(std::size_t obstacle) const;

  // Replaces the terrain, or removes it with nullopt. Vehicles and pushable
  // obstacles inside it are lifted onto it. Throws std::invalid_argument for a
  // grid that isn't valid (see TerrainGeometry).
  void set_terrain(std::optional<TerrainGeometry> terrain);
  [[nodiscard]] const std::optional<TerrainGeometry>& terrain() const { return terrain_; }

  // Commands applied from the next step on, until replaced.
  void set_motor_commands(std::size_t vehicle, const MotorCommands& commands);

  void step();
  // Puts every vehicle back in the state it was added with and every obstacle
  // where it was placed, and forgets all contacts, so the run that follows is the
  // same as after adding them.
  void reset();

  [[nodiscard]] std::uint64_t step_count() const { return steps_; }
  [[nodiscard]] double time() const { return static_cast<double>(steps_) * step_size_; }
  [[nodiscard]] double step_size() const { return step_size_; }
  [[nodiscard]] std::span<const Vehicle> vehicles() const { return vehicles_; }
  [[nodiscard]] std::span<const ObstacleGeometry> obstacles() const { return obstacles_; }

 private:
  struct Physics;  // The rigid bodies, kept out of this header.

  void add_body(Vehicle& vehicle);
  [[nodiscard]] std::uint32_t add_body(const ObstacleGeometry& obstacle);
  void add_terrain_body();
  void remove_body(std::uint32_t body);
  // Lifts what is inside an obstacle or the terrain onto it.
  void lift_out_of_obstacles(Vehicle& vehicle);
  void lift_out_of_obstacles(std::size_t obstacle);
  void lift_obstacles();
  void lift_everything();
  // Lifts the body onto whatever it is inside; returns whether it moved.
  bool lift(std::uint32_t body);

  double step_size_;
  std::uint64_t seed_;
  std::uint64_t steps_ = 0;  // Counting steps avoids drift from summing step sizes.
  std::uint64_t vehicles_added_ = 0;
  std::vector<Vehicle> vehicles_;
  std::vector<ObstacleGeometry> obstacles_;
  std::vector<std::uint32_t> obstacle_bodies_;  // The physics body of each obstacle.
  std::optional<TerrainGeometry> terrain_;
  std::unique_ptr<Physics> physics_;
};

}  // namespace sim
