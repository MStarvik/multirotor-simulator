#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <multirotor_sim/sim.h>

#include "runtime/sim_runner.hpp"

// Converts between simulator socket messages (multirotor_sim/sim.h) and the
// simulator's own types, for both ends of the socket.

namespace sim::ipc {

using Float3 = std::array<float, 3>;

struct VizMarker {
  Float3 position;
  Float3 color;
  float size;
};

struct VizPath {
  std::vector<Float3> points;
  Float3 color;
  float width;
};

using VizDrawing = std::variant<VizMarker, VizPath>;

// Everyone's drawings, by an id unique in the simulator.
struct VizScene {
  std::uint64_t version = 0;  // Increases with every change.
  std::map<std::uint32_t, VizDrawing> drawings;
};

// A vehicle as SIM_VIEW_SCENE describes it.
struct SceneVehicle {
  std::string name;
  std::size_t rotor_count = 0;
  double arm_length = 0.0;  // m
  double mass = 0.0;        // kg
  Vec3 start_position;      // Where a reset puts it.
  double start_yaw = 0.0;   // rad clockwise from north.
  Vec3 position;
  Quat attitude;
  bool waiting_for_controller = false;
  bool controller_connected = false;
};

// Everything in the simulation, as SIM_VIEW_SCENE describes it.
struct Scene {
  double time = 0.0;
  double real_time_factor = 0.0;
  bool paused = false;
  std::vector<SceneVehicle> vehicles;
  std::vector<runtime::Obstacle> obstacles;
};

// A SIM_CTL_SPAWN_VEHICLE request.
struct SpawnRequest {
  std::string name;
  Vec3 position;
  double yaw = 0.0;      // rad clockwise from north.
  std::string vehicle;   // The vehicle file's XML.
};

// The largest message either end sends: a full path, the largest vehicle file, the
// most vehicles or obstacles, a scene with both, or the largest terrain.
inline constexpr std::size_t max_message_size =
    std::max({sizeof(sim_viz_path) + SIM_VIZ_MAX_PATH_POINTS * sizeof(Float3),
              sizeof(sim_ctl_spawn_vehicle) + SIM_MAX_VEHICLE_FILE_SIZE,
              sizeof(sim_view_vehicles) + SIM_MAX_VEHICLES * sizeof(sim_view_vehicle),
              sizeof(sim_view_obstacles) + SIM_MAX_OBSTACLES * sizeof(sim_obstacle),
              sizeof(sim_view_scene) + SIM_MAX_VEHICLES * sizeof(sim_view_scene_vehicle) +
                  SIM_MAX_OBSTACLES * sizeof(sim_obstacle),
              sizeof(sim_view_terrain) + SIM_MAX_TERRAIN_SAMPLES * SIM_MAX_TERRAIN_SAMPLES * sizeof(float)});

template <typename T>
[[nodiscard]] T read_as(std::span<const std::byte> bytes) {
  T value;
  std::memcpy(&value, bytes.data(), sizeof value);  // memcpy, since the bytes may be unaligned.
  return value;
}

template <typename T>
[[nodiscard]] std::vector<std::byte> to_bytes(const T& message) {
  const auto bytes = std::as_bytes(std::span{&message, 1});
  return {bytes.begin(), bytes.end()};
}

// Up to the first NUL, or all of it.
[[nodiscard]] std::string read_name(const char (&name)[SIM_NAME_SIZE]);
// Truncates names that are too long.
void write_name(std::string_view name, char (&to)[SIM_NAME_SIZE]);

[[nodiscard]] sim_header make_header(std::uint32_t type, std::uint32_t id = 0);

// The rest throw std::invalid_argument for a malformed message.

// A SIM_VIZ_MARKER or SIM_VIZ_PATH message.
[[nodiscard]] VizDrawing decode_drawing(std::span<const std::byte> message);
[[nodiscard]] std::vector<std::byte> encode_drawing(std::uint32_t id, const VizDrawing& drawing);

// SIM_CTL_SPAWN_VEHICLE. Encoding throws std::invalid_argument for a vehicle file
// that is too large; decoding doesn't check the values.
[[nodiscard]] std::vector<std::byte> encode_spawn(std::uint32_t request_id, const SpawnRequest& request);
[[nodiscard]] SpawnRequest decode_spawn(std::span<const std::byte> message);

// SIM_VIEW_VEHICLES. Only what a viewer needs survives the trip: names, controller
// kinds, and the rotors' layout and propeller size.
[[nodiscard]] std::vector<std::byte> encode_vehicles(const runtime::Roster& roster);
[[nodiscard]] std::shared_ptr<const runtime::Roster> decode_vehicles(std::span<const std::byte> message);

// An obstacle, for SIM_CTL_SET_OBSTACLE and SIM_VIEW_OBSTACLES. Decoding doesn't
// check the values; the runner does.
[[nodiscard]] sim_obstacle encode_obstacle(const runtime::Obstacle& obstacle);
[[nodiscard]] runtime::Obstacle decode_obstacle(const sim_obstacle& obstacle);

// SIM_VIEW_OBSTACLES.
[[nodiscard]] std::vector<std::byte> encode_obstacles(const runtime::Obstacles& obstacles);
[[nodiscard]] std::shared_ptr<const runtime::Obstacles> decode_obstacles(std::span<const std::byte> message);

// SIM_VIEW_TERRAIN. Heights travel as floats.
[[nodiscard]] std::vector<std::byte> encode_terrain(const runtime::Terrain& terrain);
[[nodiscard]] std::shared_ptr<const runtime::Terrain> decode_terrain(std::span<const std::byte> message);

// SIM_VIEW_STATE. Only the time, pause, real-time factor and the vehicles'
// positions, attitudes, waiting and connection survive the trip. Decoding leaves the
// snapshot's obstacles alone.
[[nodiscard]] std::vector<std::byte> encode_state(std::uint32_t request_id, const runtime::Snapshot& snapshot);
// Into a snapshot of the roster with the same version; returns false, leaving the
// snapshot alone, if the state is for another one.
[[nodiscard]] bool decode_state(std::span<const std::byte> message, const std::shared_ptr<const runtime::Roster>& roster,
                                runtime::Snapshot& snapshot);

// SIM_VIEW_SCENE.
[[nodiscard]] std::vector<std::byte> encode_scene(std::uint32_t request_id, const runtime::Snapshot& snapshot);
[[nodiscard]] Scene decode_scene(std::span<const std::byte> message);

}  // namespace sim::ipc
