#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "assets/sha256.hpp"
#include "runtime/flight_controller.hpp"
#include "runtime/triple_buffer.hpp"
#include "sim/simulation.hpp"

namespace sim::runtime {

// Instance and vehicle names become part of socket paths, which are short: up to
// max_name_length letters, digits, '-', '_' and '.', not starting with '.'.
inline constexpr std::size_t max_name_length = 32;
[[nodiscard]] bool is_valid_name(std::string_view name);

inline constexpr std::size_t max_vehicles = 256;
inline constexpr std::size_t max_obstacles = 1024;

// How something looks: an asset (a visual mesh) in its own frame, scaled along its
// axes, with its colors multiplied by a tint.
struct Visual {
  assets::AssetId asset{};
  Vec3 scale{1.0, 1.0, 1.0};
  std::array<float, 3> tint{1.0f, 1.0f, 1.0f};
};

// Everything needed to add a vehicle to the simulation.
struct VehicleSpec {
  std::string name;  // Unique in the simulation; names the vehicle's SITL socket.
  MultirotorModel model;
  VehicleState initial_state;  // Also where a reset puts it.
  // Without one, it is drawn as a mesh made from its rotors.
  std::optional<Visual> visual{};
};

// The vehicles in the simulation. Replaced, never changed, when vehicles come or go,
// so snapshots share it.
struct Roster {
  std::uint64_t version = 0;  // Increases with every change.
  std::vector<VehicleSpec> vehicles;
};

using ObstacleShape = sim::ObstacleShape;

// Something in the way, which vehicles collide with: fixed, or pushable.
struct Obstacle {
  std::string name;  // Unique among the obstacles.
  ObstacleShape shape = ObstacleShape::box;
  // The center of its base, world frame, m. Where a pushable one starts, and where
  // a reset puts it back.
  Vec3 position;
  // Box: length along its heading, width, height. Cylinder: diameter, unused,
  // height. m.
  Vec3 size{1.0, 1.0, 1.0};
  double yaw = 0.0;  // Heading, rad clockwise from north.
  double mass = 0.0;  // kg; 0 for fixed in place, more for pushable.
  std::array<float, 3> color{0.55f, 0.55f, 0.58f};  // Linear RGB.

  [[nodiscard]] ObstacleGeometry geometry() const {
    return {.shape = shape, .position = position, .size = size, .yaw = yaw, .mass = mass};
  }
};

// Replaced, never changed, when obstacles come, go or move, so snapshots share it.
struct Obstacles {
  std::uint64_t version = 0;  // Increases with every change.
  std::vector<Obstacle> obstacles;
};

// Uneven ground, lying on the ground plane. It doesn't change while the
// simulation runs.
struct Terrain {
  TerrainGeometry geometry;
  std::array<float, 3> color{0.42f, 0.38f, 0.26f};  // Linear RGB.
};

struct VehicleSnapshot {
  VehicleState state;
  SensorReadings sensors;
  bool waiting_for_controller = false;  // Its flight controller hasn't answered yet.
  bool controller_connected = false;    // Always, for a built-in flight controller.
};

// What the simulation publishes after every step for observers such as the viewer.
struct Snapshot {
  double time = 0.0;  // Simulation time, s.
  std::shared_ptr<const Roster> roster;
  std::vector<VehicleSnapshot> vehicles{};  // In roster order.
  std::shared_ptr<const Obstacles> obstacles;
  // Where each obstacle is now, in the order of obstacles->obstacles: the center of
  // its base and its attitude. Pushable ones move; fixed ones are where they were
  // placed.
  std::vector<Pose> obstacle_poses{};
  std::shared_ptr<const Terrain> terrain{};  // None without terrain.
  double real_time_factor = 0.0;  // Recent simulated seconds per wall-clock second.
  bool paused = false;
};

struct SetPilotInput {
  std::string vehicle;  // Empty for every vehicle.
  PilotInput input;
};
struct Reset {};
struct SetPaused {
  bool paused;
};
// Only for a RealTime clock.
struct SetSpeed {
  double speed;
};
// Adds a vehicle, which stays until removed. If its flight controller is external,
// it holds the simulation until that connects.
struct SpawnVehicle {
  VehicleSpec vehicle;
};
struct RemoveVehicle {
  std::string name;
};
// Adds an obstacle, or replaces the one with the same name.
struct SetObstacle {
  Obstacle obstacle;
};
struct RemoveObstacle {
  std::string name;
};
using Command = std::variant<SetPilotInput, Reset, SetPaused, SetSpeed, SpawnVehicle, RemoveVehicle, SetObstacle,
                             RemoveObstacle>;

enum class Status { ok, invalid, not_found, exists, unsupported, failed };

struct CommandResult {
  Status status = Status::ok;
  std::string message;  // Explains a failure.
};

// Called on the simulation thread once a command has been applied, or has failed,
// and its effect published in a snapshot.
using Completion = std::function<void(const CommandResult&)>;

// Steps run in step with wall-clock time, scaled by speed (2 = twice as fast).
struct RealTime {
  double speed = 1.0;
};
// Steps run back to back, as fast as the CPU and the flight controllers allow.
// Without vehicles, the simulation waits for one rather than racing ahead.
struct AsFastAsPossible {};
using ClockPolicy = std::variant<RealTime, AsFastAsPossible>;

// Makes the flight controller for a new vehicle. Throws if it can't.
using ControllerFactory = std::function<std::unique_ptr<FlightController>(const VehicleSpec&)>;

// Runs a Simulation with a FlightController per vehicle under a clock policy. A
// step is taken once every flight controller has answered it, so an external one
// that is slow or not yet connected holds the whole simulation.
//
// run() executes on one thread. Other threads may push() commands, which are
// applied between steps. Snapshots are published after every step, to latest() and
// to any other readers, each of which one thread may read.
class SimRunner {
 public:
  SimRunner(double step_size, std::uint64_t seed, ControllerFactory make_controller, ClockPolicy clock);

  // Only before run() is first called; later, push a SpawnVehicle. Throws if the
  // vehicle can't be added.
  void add_vehicle(VehicleSpec spec);
  // Only before run() is first called; later, push a SetObstacle. Throws
  // std::invalid_argument if the obstacle is invalid.
  void add_obstacle(const Obstacle& obstacle);
  // Only before run() is first called. Throws std::invalid_argument if the
  // terrain is invalid.
  void set_terrain(const Terrain& terrain);

  // Steps until the simulation time reaches `until` or a stop is requested.
  void run(std::stop_token stop, double until = std::numeric_limits<double>::infinity());

  // Thread safe. `done` is called on the simulation thread.
  void push(Command command, Completion done = {});

  // The reference stays valid until the next call. Single consumer thread only.
  [[nodiscard]] const Snapshot& latest() { return snapshots_.latest(); }

  // Another reader of snapshots, for another thread; it lives as long as the runner.
  // Only before run() is first called.
  [[nodiscard]] TripleBuffer<Snapshot>& add_snapshot_reader();

  // Called with every snapshot as it is published, on the simulation thread: after
  // every step, after commands are applied, and every few milliseconds while paused
  // or waiting. It must be quick. Only before run() is first called.
  void add_snapshot_observer(std::function<void(const Snapshot&)> observer);

 private:
  struct Vehicle {
    std::unique_ptr<FlightController> controller;
    // The controller's answer for the current step, kept until all have answered.
    std::optional<MotorCommands> answer;
  };

  void apply_commands();
  // Throws std::invalid_argument if the spec is invalid, and anything the controller
  // factory throws.
  void add(VehicleSpec spec);
  void remove(std::size_t index);
  [[nodiscard]] CommandResult set_obstacle(const Obstacle& obstacle);
  void change_roster(const std::function<void(std::vector<VehicleSpec>&)>& change);
  [[nodiscard]] CommandResult apply(const Command& command);
  // Returns the vehicle's index in the roster, if there is one with that name.
  [[nodiscard]] std::optional<std::size_t> find_vehicle(const std::string& name) const;
  // Returns false if some flight controller wasn't ready, so no step was taken.
  [[nodiscard]] bool step();
  void publish();

  Simulation simulation_;
  ControllerFactory make_controller_;
  std::shared_ptr<const Roster> roster_;
  std::shared_ptr<const Obstacles> obstacles_;
  std::shared_ptr<const Terrain> terrain_;
  std::vector<Vehicle> vehicles_;  // In roster order, which is also the simulation's.
  ClockPolicy clock_;
  bool paused_ = false;
  bool waiting_for_controllers_ = false;
  bool repace_ = false;  // Restart real-time pacing from the current time.
  double real_time_factor_ = 0.0;

  std::mutex commands_mutex_;
  // Guarded by commands_mutex_.
  std::vector<std::pair<Command, Completion>> pending_commands_;
  // Reused between steps to avoid allocating.
  std::vector<std::pair<Command, Completion>> applying_commands_;
  std::vector<CommandResult> applied_results_;

  Snapshot next_snapshot_;  // Reused between steps to avoid allocating.
  TripleBuffer<Snapshot> snapshots_;
  std::vector<std::unique_ptr<TripleBuffer<Snapshot>>> other_readers_;
  std::vector<std::function<void(const Snapshot&)>> observers_;
};

}  // namespace sim::runtime
