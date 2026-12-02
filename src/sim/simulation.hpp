#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "sim/math.hpp"
#include "sim/multirotor.hpp"
#include "sim/obstacle.hpp"
#include "sim/sensors.hpp"
#include "sim/vehicle_state.hpp"

namespace sim {

// Normalized speed command per rotor, in [0, 1].
using MotorCommands = std::array<double, max_rotors>;

// One multirotor in a Simulation: its motors, the forces on it, and its sensors.
// The Simulation moves it as a rigid body.
class Vehicle {
 public:
  [[nodiscard]] const VehicleState& state() const { return state_; }
  // Measurements of the current state.
  [[nodiscard]] const SensorReadings& sensors() const { return sensors_.readings(); }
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
  Sensors sensors_;
  std::uint32_t body_ = 0;  // The physics body, while the Simulation has one for it.
};

// Any number of vehicles over flat ground, advanced together in fixed steps.
// Vehicles collide with the ground, with obstacles and with each other.
//
// This is the whole simulation: it knows nothing about wall-clock time, threads,
// or rendering, so it runs identically headless, in a viewer, or in tests.
class Simulation {
 public:
  // The seed drives all sensor noise, so equal seeds and inputs give equal runs.
  // Each vehicle gets its own noise, derived from the seed and how many vehicles
  // were added before it.
  explicit Simulation(double step_size = 0.001, std::uint64_t seed = 1);
  ~Simulation();
  Simulation(Simulation&&) noexcept;
  Simulation& operator=(Simulation&&) noexcept;

  // Returns the new vehicle's index. Vehicles are numbered in the order they are
  // added; removing one moves those after it down by one. A vehicle placed lower
  // than it can rest on the ground is lifted onto it, so a height of 0 means
  // landed. Its on_ground is worked out, not taken from the initial state.
  std::size_t add_vehicle(MultirotorModel model, const VehicleState& initial_state = {});
  void remove_vehicle(std::size_t vehicle);

  // Obstacles are numbered like vehicles. Changing one moves or reshapes it in
  // place. Reset leaves them as they are. A vehicle found inside an obstacle,
  // when either is placed or on reset, is lifted onto its top. All throw
  // std::invalid_argument for a size that isn't positive or anything that isn't
  // finite.
  std::size_t add_obstacle(const ObstacleGeometry& obstacle);
  void set_obstacle(std::size_t obstacle, const ObstacleGeometry& geometry);
  void remove_obstacle(std::size_t obstacle);

  // Commands applied from the next step on, until replaced.
  void set_motor_commands(std::size_t vehicle, const MotorCommands& commands);

  void step();
  // Puts every vehicle back in the state it was added with, and forgets all
  // contacts, so the run that follows is the same as after adding them.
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
  void remove_body(std::uint32_t body);
  void lift_out_of_obstacles(Vehicle& vehicle);

  double step_size_;
  std::uint64_t seed_;
  std::uint64_t steps_ = 0;  // Counting steps avoids drift from summing step sizes.
  std::uint64_t vehicles_added_ = 0;
  std::vector<Vehicle> vehicles_;
  std::vector<ObstacleGeometry> obstacles_;
  std::vector<std::uint32_t> obstacle_bodies_;  // The physics body of each obstacle.
  std::unique_ptr<Physics> physics_;
};

}  // namespace sim
