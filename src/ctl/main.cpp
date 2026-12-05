#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <format>
#include <map>
#include <numbers>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sys/socket.h>

#include <multirotor_sim/sim.h>

#include "assets/sha256.hpp"
#include "files/vehicle_file.hpp"
#include "ipc/messages.hpp"
#include "ipc/unix_socket.hpp"
#include "runtime/options.hpp"
#include "sim/multirotor.hpp"

// Sends one request to a running simulator over its simulator socket, and reports
// the answer. Exits with failure if the simulator refuses it.
//
// Positions are printed as the commands take them: north, east, down, in meters.

namespace {

using sim::ipc::UniqueFd;

constexpr std::string_view usage = R"(Usage: {} [--instance NAME | --socket-dir DIR] COMMAND

Commands:
  status                show the time, the vehicles and the obstacles
  pause                 pause the simulation
  resume                resume it
  reset                 put every vehicle and pushable obstacle back where it
                        started
  speed FACTOR          run at FACTOR times real time
  spawn NAME [options]  add a vehicle, from a vehicle file or generated as a
                        symmetric frame (default: a 1 kg quadrotor); it waits
                        for a flight controller on vehicles/NAME.sock:
      --at N,E[,D]        where it starts, m (default: 0,0,0; D is down, so <= 0,
                          and a vehicle too low to fit is put on the ground)
      --yaw DEGREES       heading, clockwise from north (default: 0)
      --file FILE         the vehicle file; the mesh it names is uploaded too
      --rotors N, --arm-length M, --mass KG
                          the frame, as multirotor-sim-make-vehicle takes them
  remove NAME           remove a vehicle
  obstacle NAME box|cylinder [options]
                        add an obstacle, or move or change the one with that
                        name; a vehicle inside it is lifted onto it:
      --at N,E[,D]        the center of its base, m (default: 0,0,0); where a
                          pushable one starts, and where a reset puts it
      --size L,W,H        box: length along its heading, width and height;
                          cylinder: diameter, ignored, height (default: 1,1,1)
      --yaw DEGREES       heading, clockwise from north (default: 0)
      --color R,G,B       linear RGB in [0, 1] (default: grey)
      --mass KG           makes it pushable: vehicles push it and it falls
                          (default: 0, fixed in place)
  remove-obstacle NAME  remove an obstacle

The simulator is the one named by --instance (default: default), or the one with
its sockets in --socket-dir.
)";

constexpr int reply_timeout_ms = 5000;

double parse_number(std::string_view what, std::string_view text) {
  double value = 0.0;
  const char* const end = text.data() + text.size();
  const auto [parsed_end, error] = std::from_chars(text.data(), end, value);
  if (error != std::errc{} || parsed_end != end) {
    throw std::invalid_argument{std::format("invalid value for {}: '{}'", what, text)};
  }
  return value;
}

// Comma-separated numbers, between min_count and max_count of them.
std::vector<double> parse_list(std::string_view what, std::string_view text, std::size_t min_count,
                               std::size_t max_count) {
  std::vector<double> values;
  for (std::size_t start = 0; start <= text.size();) {
    const std::size_t comma = std::min(text.find(',', start), text.size());
    values.push_back(parse_number(what, text.substr(start, comma - start)));
    start = comma + 1;
  }
  if (values.size() < min_count || values.size() > max_count) {
    throw std::invalid_argument{min_count == max_count
                                    ? std::format("{} takes {} comma-separated numbers", what, min_count)
                                    : std::format("{} takes {} to {} comma-separated numbers", what, min_count,
                                                  max_count)};
  }
  return values;
}

void copy_name(std::string_view name, char (&to)[SIM_NAME_SIZE]) {
  if (name.empty() || name.size() > SIM_NAME_SIZE) {
    throw std::invalid_argument{std::format("vehicle names are 1 to {} characters", SIM_NAME_SIZE)};
  }
  std::memcpy(to, name.data(), name.size());
}

sim_header header(std::uint32_t type) {
  return {.type = type, .version = SIM_PROTOCOL_VERSION, .id = 1, .reserved = 0};
}

// The spawn command's arguments after the name. The assets its vehicle file names,
// which must be uploaded first, go in `assets`.
std::vector<std::byte> make_spawn(std::string_view name, std::span<char* const> args,
                                  std::map<sim::assets::AssetId, std::vector<std::byte>>& assets) {
  sim::ipc::SpawnRequest request{.name = std::string{name}, .position = {}, .yaw = 0.0, .vehicle = {}};
  char unused[SIM_NAME_SIZE];
  copy_name(name, unused);  // Checks the length.
  sim::SymmetricFrame frame;
  bool frame_given = false;
  std::filesystem::path file;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view option = args[i];
    const auto value = [&] {
      if (i + 1 >= args.size()) {
        throw std::invalid_argument{std::format("{} needs a value", option)};
      }
      return std::string_view{args[++i]};
    };
    if (option == "--at") {
      const auto position = parse_list(option, value(), 2, 3);
      request.position = {position[0], position[1], position.size() > 2 ? position[2] : 0.0};
    } else if (option == "--yaw") {
      request.yaw = parse_number(option, value()) * std::numbers::pi / 180.0;
    } else if (option == "--file") {
      file = value();
    } else if (option == "--rotors") {
      frame.rotor_count = static_cast<int>(parse_number(option, value()));
      frame_given = true;
    } else if (option == "--arm-length") {
      frame.arm_length = parse_number(option, value());
      frame_given = true;
    } else if (option == "--mass") {
      frame.body.mass = parse_number(option, value());
      frame_given = true;
    } else {
      throw std::invalid_argument{std::format("unknown spawn option '{}'", option)};
    }
  }
  if (!file.empty() && frame_given) {
    throw std::invalid_argument{"give either --file or the frame, not both"};
  }
  if (file.empty()) {
    request.vehicle = sim::files::write_vehicle(sim::make_multirotor(frame));
  } else {
    // The simulator can't read this machine's files, so the vehicle goes as text
    // naming its mesh by the asset it is uploaded as.
    sim::files::Vehicle vehicle = sim::files::load_vehicle(file);
    request.vehicle = sim::files::write_vehicle(vehicle.model, vehicle.visual);
    assets = std::move(vehicle.assets);
  }
  return sim::ipc::encode_spawn(1, request);
}

// The obstacle command's arguments after the name.
sim_ctl_set_obstacle parse_obstacle(std::string_view name, std::span<char* const> args) {
  sim_ctl_set_obstacle request{};
  request.header = header(SIM_CTL_SET_OBSTACLE);
  sim_obstacle& obstacle = request.obstacle;
  copy_name(name, obstacle.name);
  const std::string_view shape = args.empty() ? "" : args.front();
  if (shape == "box") {
    obstacle.shape = SIM_OBSTACLE_BOX;
  } else if (shape == "cylinder") {
    obstacle.shape = SIM_OBSTACLE_CYLINDER;
  } else {
    throw std::invalid_argument{"an obstacle is a box or a cylinder"};
  }
  obstacle.size[0] = obstacle.size[1] = obstacle.size[2] = 1.0;
  obstacle.color[0] = obstacle.color[1] = 0.55f;
  obstacle.color[2] = 0.58f;

  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string_view option = args[i];
    const auto value = [&] {
      if (i + 1 >= args.size()) {
        throw std::invalid_argument{std::format("{} needs a value", option)};
      }
      return std::string_view{args[++i]};
    };
    if (option == "--at") {
      std::ranges::copy(parse_list(option, value(), 2, 3), obstacle.position);
    } else if (option == "--size") {
      std::ranges::copy(parse_list(option, value(), 3, 3), obstacle.size);
    } else if (option == "--yaw") {
      obstacle.yaw = parse_number(option, value()) * std::numbers::pi / 180.0;
    } else if (option == "--color") {
      const auto color = parse_list(option, value(), 3, 3);
      for (std::size_t c = 0; c < 3; ++c) {
        obstacle.color[c] = static_cast<float>(color[c]);
      }
    } else if (option == "--mass") {
      obstacle.mass = parse_number(option, value());
    } else {
      throw std::invalid_argument{std::format("unknown obstacle option '{}'", option)};
    }
  }
  return request;
}

// The request for a command, as bytes to send, and the assets to upload before it.
std::vector<std::byte> make_request(std::string_view command, std::span<char* const> args,
                                    std::map<sim::assets::AssetId, std::vector<std::byte>>& assets) {
  const auto bytes = [](const auto& message) {
    const auto view = std::as_bytes(std::span{&message, 1});
    return std::vector<std::byte>(view.begin(), view.end());
  };
  const auto argument = [&](std::size_t i) {
    if (i >= args.size()) {
      throw std::invalid_argument{std::format("{} needs more arguments (see --help)", command)};
    }
    return std::string_view{args[i]};
  };
  const auto no_more = [&](std::size_t count) {
    if (args.size() > count) {
      throw std::invalid_argument{std::format("too many arguments for {}", command)};
    }
  };

  if (command == "pause" || command == "resume") {
    no_more(0);
    return bytes(sim_ctl_pause{.header = header(SIM_CTL_PAUSE), .paused = command == "pause", .reserved = 0});
  }
  if (command == "status") {
    no_more(0);
    return bytes(header(SIM_CTL_GET_SCENE));
  }
  if (command == "reset") {
    no_more(0);
    return bytes(header(SIM_CTL_RESET));
  }
  if (command == "speed") {
    no_more(1);
    return bytes(sim_ctl_set_speed{.header = header(SIM_CTL_SET_SPEED), .speed = parse_number("speed", argument(0))});
  }
  if (command == "spawn") {
    return make_spawn(argument(0), args.subspan(1), assets);
  }
  if (command == "remove") {
    no_more(1);
    sim_ctl_remove_vehicle request{.header = header(SIM_CTL_REMOVE_VEHICLE), .name = {}};
    copy_name(argument(0), request.name);
    return bytes(request);
  }
  if (command == "obstacle") {
    return bytes(parse_obstacle(argument(0), args.subspan(1)));
  }
  if (command == "remove-obstacle") {
    no_more(1);
    sim_ctl_remove_obstacle request{.header = header(SIM_CTL_REMOVE_OBSTACLE), .name = {}};
    copy_name(argument(0), request.name);
    return bytes(request);
  }
  throw std::invalid_argument{std::format("unknown command '{}' (see --help)", command)};
}

double degrees(double radians) { return radians * 180.0 / std::numbers::pi; }

void print_scene(const sim::ipc::Scene& scene) {
  std::vector<std::string_view> waiting_for;
  for (const sim::ipc::SceneVehicle& vehicle : scene.vehicles) {
    if (!vehicle.controller_connected || vehicle.waiting_for_controller) {
      waiting_for.push_back(vehicle.name);
    }
  }
  std::string state = scene.paused ? "paused" : "running";
  if (!scene.paused && !waiting_for.empty()) {
    state = "waiting for the flight controller of";
    for (std::size_t i = 0; i < waiting_for.size(); ++i) {
      state += std::format("{} {}", i == 0 ? "" : ",", waiting_for[i]);
    }
  }
  std::println("Time {:.2f} s, {}", scene.time, state);

  std::println("Vehicles:{}", scene.vehicles.empty() ? " none" : "");
  for (const sim::ipc::SceneVehicle& vehicle : scene.vehicles) {
    const sim::Vec3& p = vehicle.position;
    std::println("  {}: {} rotors, at {:.2f},{:.2f},{:.2f}, heading {:.0f}°, {}", vehicle.name,
                 vehicle.rotor_count, p.x, p.y, p.z, degrees(sim::to_euler(vehicle.attitude).yaw),
                 vehicle.controller_connected ? "flight controller connected" : "no flight controller");
  }

  std::println("Obstacles:{}", scene.obstacles.empty() ? " none" : "");
  for (const sim::runtime::Obstacle& obstacle : scene.obstacles) {
    const sim::Vec3& p = obstacle.position;
    const sim::Vec3& s = obstacle.size;
    // Where a pushable one was placed, not where it has been pushed to.
    const std::string pushable = obstacle.mass > 0.0 ? std::format(", pushable, {:.3g} kg", obstacle.mass) : "";
    if (obstacle.shape == sim::runtime::ObstacleShape::cylinder) {
      std::println("  {}: cylinder at {:.2f},{:.2f},{:.2f}, diameter {:.2f}, height {:.2f}{}", obstacle.name, p.x, p.y,
                   p.z, s.x, s.z, pushable);
    } else {
      std::println("  {}: box at {:.2f},{:.2f},{:.2f}, size {:.2f},{:.2f},{:.2f}, heading {:.0f}°{}", obstacle.name,
                   p.x, p.y, p.z, s.x, s.y, s.z, degrees(obstacle.yaw), pushable);
    }
  }
}

// The next message from the simulator, into `answer`. Throws if none comes in time.
void receive_answer(const UniqueFd& fd, std::vector<std::byte>& answer) {
  answer.resize(sim::ipc::max_message_size);
  pollfd entry{.fd = fd.get(), .events = POLLIN, .revents = 0};
  const ssize_t length =
      ::poll(&entry, 1, reply_timeout_ms) == 1 ? ::recv(fd.get(), answer.data(), answer.size(), 0) : -1;
  if (length < static_cast<ssize_t>(sizeof(sim_header))) {
    throw std::runtime_error{"the simulator didn't answer"};
  }
  answer.resize(static_cast<std::size_t>(length));
}

// Adds an asset to the simulator, as a sealed memfd.
void upload(const UniqueFd& fd, std::span<const std::byte> contents) {
  const UniqueFd memfd{::memfd_create("asset", MFD_CLOEXEC | MFD_ALLOW_SEALING)};
  if (!memfd || ::write(memfd.get(), contents.data(), contents.size()) != static_cast<ssize_t>(contents.size()) ||
      ::fcntl(memfd.get(), F_ADD_SEALS, F_SEAL_WRITE | F_SEAL_SHRINK | F_SEAL_GROW) != 0) {
    throw std::system_error{errno, std::generic_category(), "could not make a memfd for an asset"};
  }
  const sim_header request = header(SIM_CTL_SET_ASSET);
  const std::array fds{memfd.get()};
  if (sim::ipc::send_with_fds(fd.get(), std::as_bytes(std::span{&request, 1}), fds) < 0) {
    throw std::system_error{errno, std::generic_category(), "could not send an asset"};
  }
  std::vector<std::byte> answer;
  receive_answer(fd, answer);
  const auto reply = sim::ipc::read_as<sim_ctl_reply>(answer);
  if (answer.size() != sizeof reply || reply.status != SIM_OK) {
    throw std::runtime_error{std::format("the simulator refused an asset: {}", reply.message)};
  }
}

int run(std::span<char* const> args) {
  const std::string_view program = args.front();
  std::filesystem::path socket_directory;
  std::string_view instance = "default";
  std::size_t i = 1;
  for (; i < args.size() && std::string_view{args[i]}.starts_with("--"); ++i) {
    const std::string_view option = args[i];
    if (option == "--help") {
      std::print(usage, program);
      return EXIT_SUCCESS;
    }
    if (i + 1 >= args.size()) {
      throw std::invalid_argument{std::format("{} needs a value", option)};
    }
    if (option == "--instance") {
      instance = args[++i];
    } else if (option == "--socket-dir") {
      socket_directory = args[++i];
    } else {
      throw std::invalid_argument{std::format("unknown option '{}' (see --help)", option)};
    }
  }
  if (i >= args.size()) {
    throw std::invalid_argument{"no command given (see --help)"};
  }
  if (socket_directory.empty()) {
    socket_directory = sim::runtime::default_socket_directory(instance);
  }

  std::map<sim::assets::AssetId, std::vector<std::byte>> assets;
  const std::vector<std::byte> request = make_request(args[i], args.subspan(i + 1), assets);
  const std::filesystem::path socket = socket_directory / "sim.sock";
  UniqueFd fd;
  try {
    fd = sim::ipc::connect_to(socket);
  } catch (const std::system_error&) {
    throw std::runtime_error{std::format("could not connect to {}; is the simulator running?", socket.native())};
  }
  for (const auto& [id, contents] : assets) {
    upload(fd, contents);
  }
  if (::send(fd.get(), request.data(), request.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(request.size())) {
    throw std::system_error{errno, std::generic_category(), "could not send the request"};
  }

  std::vector<std::byte> answer;
  receive_answer(fd, answer);
  if (sim::ipc::read_as<sim_header>(answer).type == SIM_VIEW_SCENE) {
    print_scene(sim::ipc::decode_scene(answer));
    return EXIT_SUCCESS;
  }
  if (answer.size() != sizeof(sim_ctl_reply) || sim::ipc::read_as<sim_header>(answer).type != SIM_CTL_REPLY) {
    throw std::runtime_error{"the simulator sent an unexpected answer"};
  }
  const auto reply = sim::ipc::read_as<sim_ctl_reply>(answer);
  if (reply.status != SIM_OK) {
    std::println(stderr, "error: {}", reply.message);
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run({argv, static_cast<std::size_t>(argc)});
  } catch (const std::exception& error) {
    std::println(stderr, "error: {}", error.what());
    return EXIT_FAILURE;
  }
}
