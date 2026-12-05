#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "sim/math.hpp"

namespace sim::runtime {

// How the viewer's camera follows a vehicle.
enum class CameraMode {
  follow,    // From a fixed direction, south-west of it and above.
  chase,     // From behind and above, turning with it.
  overhead,  // From straight above, north up.
  fixed,     // From a fixed position, turning to keep it in view.
};

// What the pilot's sticks set.
enum class FlightMode {
  angle,  // Roll and pitch angles, yaw rate and climb rate.
  rate,   // Roll, pitch and yaw rates and collective thrust: acro.
};

struct Options {
  // Simulator and recorder: the scene file the simulation starts with, if any.
  std::filesystem::path scene;
  // Pilot and example client: the vehicles to fly, by the names of their SITL
  // sockets. Empty when not given.
  std::vector<std::string> vehicles;
  double step_size = 0.001;  // s
  std::uint64_t seed = 1;    // Sensor noise seed.
  std::string instance = "default";         // Names this simulator's socket directory.
  std::filesystem::path socket_directory;  // Where the SITL and drawing sockets are created.
  double speed = 1.0;      // Simulation speed relative to real time.
  bool unpaced = false;    // Simulator: run as fast as the flight controllers allow.
  std::uint32_t msaa_samples = 4;  // Viewer only: anti-aliasing samples per pixel.
  double camera_distance = 2.4;    // Viewer only: follow camera distance, m.
  std::string follow;              // Viewer and recorder: the vehicle the camera follows; empty for the first.
  CameraMode camera = CameraMode::follow;  // Viewer and recorder.
  Vec3 camera_position{-8.0, -8.0, -3.0};  // Viewer and recorder, CameraMode::fixed: world frame, m.
  bool viewer = false;               // Simulator: open a viewer.
  bool exit_with_simulator = false;  // Viewer: exit when the simulator does, rather than waiting for another.
  // Simulated seconds to run. Simulator: then exit (default: until interrupted).
  // Recorder: the length of the video (default: 10).
  std::optional<double> duration;
  bool demo = false;  // Pilot: fly the demo flight instead of the sticks.
  FlightMode flight_mode = FlightMode::angle;  // Pilot.
  // Pilot: the joystick it flies with when one is connected; empty for the first
  // found.
  std::filesystem::path joystick_device;
  std::string channel_order = "TAER";  // Pilot: the joystick's first four axes, of AETR.
  std::filesystem::path output;  // Recorder only: the video file to write.
  std::uint32_t frame_rate = 30;  // Recorder only.
  std::uint32_t width = 1280;     // Recorder only: video size in pixels.
  std::uint32_t height = 720;
};

// As --camera and --mode take them.
[[nodiscard]] std::string_view to_string(CameraMode mode);
[[nodiscard]] std::string_view to_string(FlightMode mode);

// Where the sockets of the simulator with this instance name are, by default.
[[nodiscard]] std::filesystem::path default_socket_directory(std::string_view instance);

// Parses command-line arguments (including the program name). Returns nullopt
// after printing usage for --help; throws std::invalid_argument on bad input.
std::optional<Options> parse_options(std::span<char* const> args);

}  // namespace sim::runtime
