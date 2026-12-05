// Checks the simulator socket: that drawings belong to the connection that sent
// them, that requests are applied and answered, and that subscribers are kept up to
// date without a slow one holding anything up.
//
// Usage: sim-server-test <directory for the socket>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <optional>
#include <print>
#include <source_location>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sys/socket.h>

#include <multirotor_sim/sim.h>

#include "assets/glb.hpp"
#include "assets/sha256.hpp"
#include "files/vehicle_file.hpp"
#include "ipc/asset_store.hpp"
#include "ipc/messages.hpp"
#include "ipc/sim_client.hpp"
#include "ipc/sim_server.hpp"
#include "ipc/snapshot_pool.hpp"
#include "ipc/unix_socket.hpp"
#include "runtime/sim_runner.hpp"
#include "sim/multirotor.hpp"

namespace {

using sim::ipc::connect_to;
using sim::ipc::UniqueFd;

int failures = 0;

void check(bool condition, const char* what, std::source_location where = std::source_location::current()) {
  if (!condition) {
    std::println(stderr, "{}:{}: check failed: {}", where.file_name(), where.line(), what);
    ++failures;
  }
}

// Leaves the motors off; the vehicles just sit on the ground.
class IdleController final : public sim::runtime::FlightController {
 public:
  void reset() override {}
  void set_pilot_input(const sim::runtime::PilotInput&) override {}
  [[nodiscard]] std::optional<sim::MotorCommands> update(const sim::runtime::ControllerInput&) override {
    return sim::MotorCommands{};
  }
};

template <typename Message>
void send_message(const UniqueFd& client, const Message& message) {
  ::send(client.get(), &message, sizeof message, MSG_NOSIGNAL);
}

sim_header header(std::uint32_t type, std::uint32_t id) {
  return {.type = type, .version = SIM_PROTOCOL_VERSION, .id = id, .reserved = 0};
}

void send_marker(const UniqueFd& client, std::uint32_t id) {
  send_message(client, sim_viz_marker{
                           .header = header(SIM_VIZ_MARKER, id),
                           .position = {0.0f, 0.0f, -1.0f},
                           .color = {1.0f, 1.0f, 1.0f},
                           .size = 0.1f,
                           .reserved = 0.0f,
                       });
}

// The server handles messages on its own thread; waits until it has caught up.
std::size_t drawings_after_change(const sim::ipc::SimServer& server, std::uint64_t& version) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{2};
  while (server.drawings_version() == version && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  const sim::ipc::VizScene scene = server.drawings();
  version = scene.version;
  return scene.drawings.size();
}

// The next reply, or an empty one with status -1 if none comes in time.
sim_ctl_reply receive_reply(const UniqueFd& client) {
  sim_ctl_reply reply{};
  reply.status = -1;
  pollfd entry{.fd = client.get(), .events = POLLIN, .revents = 0};
  if (::poll(&entry, 1, 2000) == 1) {
    ::recv(client.get(), &reply, sizeof reply, 0);
  }
  return reply;
}

void test_drawings(const sim::ipc::SimServer& server, const std::filesystem::path& socket) {
  std::uint64_t version = server.drawings_version();
  const UniqueFd first = connect_to(socket);
  UniqueFd second = connect_to(socket);

  send_marker(first, 1);
  check(drawings_after_change(server, version) == 1, "a marker is drawn");
  send_marker(second, 1);
  check(drawings_after_change(server, version) == 2, "clients with the same id don't replace each other");
  send_marker(first, 1);
  check(drawings_after_change(server, version) == 2, "a client replaces its own drawing");
  send_message(first, header(SIM_VIZ_CLEAR, 0));
  check(drawings_after_change(server, version) == 1, "a client only clears its own drawings");
  second.reset();
  check(drawings_after_change(server, version) == 0, "a client's drawings go when it disconnects");
}

void test_requests(const std::filesystem::path& socket) {
  const UniqueFd client = connect_to(socket);

  send_message(client, sim_ctl_pause{.header = header(SIM_CTL_PAUSE, 7), .paused = 1, .reserved = 0});
  const sim_ctl_reply paused = receive_reply(client);
  check(paused.header.type == SIM_CTL_REPLY && paused.header.id == 7 && paused.status == SIM_OK,
        "pausing is answered with the request's id");

  sim_ctl_pilot_input input{.header = header(SIM_CTL_PILOT_INPUT, 8), .vehicle = {}, .sticks = {}};
  std::memcpy(input.vehicle, "nobody", 6);
  send_message(client, input);
  const sim_ctl_reply unknown = receive_reply(client);
  check(unknown.header.id == 8 && unknown.status == SIM_NOT_FOUND, "input for an unknown vehicle is refused");
  check(std::string_view{unknown.message}.contains("nobody"), "the refusal names the vehicle");

  std::memcpy(input.vehicle, "alpha", 6);
  input.header.id = 9;
  send_message(client, input);
  check(receive_reply(client).status == SIM_OK, "input for a vehicle is accepted");

  send_message(client, sim_ctl_set_speed{.header = header(SIM_CTL_SET_SPEED, 10), .speed = 2.0});
  check(receive_reply(client).status == SIM_UNSUPPORTED, "an unpaced simulator can't change speed");

  send_message(client, header(SIM_CTL_RESET, 11));
  send_message(client, header(SIM_CTL_RESET, 0));  // Asks for no reply.
  send_message(client, header(SIM_CTL_RESET, 12));
  check(receive_reply(client).header.id == 11 && receive_reply(client).header.id == 12,
        "a request with id 0 isn't answered");
}

// Receives on the client until the condition holds, or two seconds pass.
template <typename Condition>
bool receive_until(sim::ipc::SimClient& client, Condition condition) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{2};
  while (std::chrono::steady_clock::now() < deadline) {
    client.request_state();
    if (!client.receive()) {
      return false;
    }
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
  }
  return false;
}

// The largest terrain there can be, away from the vehicles.
sim::runtime::Terrain make_terrain() {
  sim::runtime::Terrain terrain{.geometry = {.rows = sim::max_terrain_samples,
                                             .columns = sim::max_terrain_samples,
                                             .heights = {},
                                             .length = 50.0,
                                             .width = 40.0,
                                             .north = 100.0,
                                             .east = -100.0},
                                .color = {0.1f, 0.2f, 0.3f}};
  for (std::size_t i = 0; i < sim::max_terrain_samples * sim::max_terrain_samples; ++i) {
    terrain.geometry.heights.push_back(static_cast<double>(i % 7) * 0.25);
  }
  return terrain;
}

void test_subscriber(const std::filesystem::path& socket) {
  sim::ipc::SimClient viewer{socket};
  check(receive_until(viewer, [&] { return viewer.snapshot().vehicles.size() == 1; }),
        "a subscriber gets the vehicles and their state");
  // Everything to see comes as objects, each drawn from an asset the viewer fetches.
  const auto object = [&](sim::ipc::ObjectKind kind) -> const sim::ipc::SceneObject* {
    const auto& objects = viewer.objects()->objects;
    const auto found = std::ranges::find(objects, kind, &sim::ipc::SceneObject::kind);
    return found != objects.end() ? &*found : nullptr;
  };
  const auto fetched = [&](const sim::ipc::SceneObject* found) {
    return found != nullptr && viewer.asset(found->visual.asset) != nullptr &&
           !viewer.asset(found->visual.asset)->empty();
  };
  check(receive_until(viewer, [&] { return fetched(object(sim::ipc::ObjectKind::terrain)); }),
        "a subscriber gets the terrain, and its asset");
  check(receive_until(viewer, [&] { return fetched(object(sim::ipc::ObjectKind::vehicle)); }),
        "a subscriber gets the vehicles, and their assets");
  if (const auto* terrain = object(sim::ipc::ObjectKind::terrain); fetched(terrain)) {
    const sim::render::Mesh mesh = sim::assets::read_glb(*viewer.asset(terrain->visual.asset));
    float highest = 0.0f;
    for (const sim::render::Vertex& vertex : mesh.vertices) {
      highest = std::min(highest, vertex.position[2]);  // Up is -z.
    }
    check(!mesh.vertices.empty() && highest == -1.5f, "the terrain's asset is its mesh");
  }
  check(viewer.snapshot().roster->vehicles.at(0).name == "alpha", "the vehicles have their names");
  const sim::ipc::SceneObject* alpha = object(sim::ipc::ObjectKind::vehicle);
  check(alpha != nullptr && alpha->name == "alpha" && alpha->index == 0, "a vehicle's object says which it is");

  UniqueFd drawer = connect_to(socket);
  send_marker(drawer, 1);
  send_marker(drawer, 2);
  check(receive_until(viewer, [&] { return viewer.drawings().drawings.size() == 2; }),
        "a subscriber gets other clients' drawings");
  drawer.reset();
  check(receive_until(viewer, [&] { return viewer.drawings().drawings.empty(); }),
        "a subscriber sees drawings go when their client disconnects");

  const UniqueFd builder = connect_to(socket);
  sim_ctl_set_obstacle obstacle{.header = header(SIM_CTL_SET_OBSTACLE, 30), .obstacle = {}};
  std::memcpy(obstacle.obstacle.name, "wall", 4);
  obstacle.obstacle.shape = SIM_OBSTACLE_BOX;
  obstacle.obstacle.size[0] = 0.3;
  obstacle.obstacle.size[1] = 4.0;
  obstacle.obstacle.size[2] = 2.0;
  send_message(builder, obstacle);
  check(receive_reply(builder).status == SIM_OK, "an obstacle is added");
  check(receive_until(viewer, [&] { return viewer.snapshot().obstacles->obstacles.size() == 1; }),
        "a subscriber gets the obstacles");
  check(receive_until(viewer,
                      [&] {
                        const auto* wall = object(sim::ipc::ObjectKind::obstacle);
                        return wall != nullptr && wall->name == "wall" && wall->visual.scale.y == 4.0 &&
                               fetched(wall);
                      }),
        "an obstacle is drawn as a unit shape scaled to its size");
  obstacle.obstacle.size[2] = 0.0;
  obstacle.header.id = 31;
  send_message(builder, obstacle);
  check(receive_reply(builder).status == SIM_INVALID, "an obstacle without height is refused");

  // A subscriber that never reads fills its socket. The others must carry on.
  sim::ipc::SimClient stuck{socket};
  const UniqueFd busy = connect_to(socket);
  for (std::uint32_t i = 0; i < 2000; ++i) {
    send_marker(busy, i);
  }
  const UniqueFd requester = connect_to(socket);
  send_message(requester, header(SIM_CTL_RESET, 20));
  check(receive_reply(requester).header.id == 20, "a stuck subscriber doesn't hold up requests");
  check(receive_until(viewer, [&] { return viewer.drawings().drawings.size() == 2000; }),
        "a stuck subscriber doesn't hold up the others");
}

// The scene, or nullopt if none comes in time.
// Subscribers get the state from snapshots in shared memory, as many as the
// simulator has places for; the rest over the socket.
void test_snapshots(const std::filesystem::path& socket) {
  std::vector<std::unique_ptr<sim::ipc::SimClient>> viewers;
  for (std::size_t i = 0; i < sim::ipc::max_snapshot_subscribers + 1; ++i) {
    viewers.push_back(std::make_unique<sim::ipc::SimClient>(socket));
  }
  bool all_have_state = true;
  for (const auto& viewer : viewers) {
    all_have_state = receive_until(*viewer, [&] { return viewer->snapshot().vehicles.size() == 1; }) && all_have_state;
  }
  check(all_have_state, "every subscriber gets the state");
  const auto with_snapshots = std::ranges::count_if(viewers, [](const auto& viewer) { return viewer->has_snapshots(); });
  check(with_snapshots == sim::ipc::max_snapshot_subscribers, "all but one subscriber get snapshots");

  sim::ipc::SimClient& viewer = *viewers.front();
  const double time = viewer.snapshot().time;
  check(receive_until(viewer, [&] { return viewer.snapshot().time > time; }), "snapshots follow the simulation");

  // One that goes frees its place for the next.
  viewers.erase(viewers.begin());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{2};
  bool place_freed = false;
  while (!place_freed && std::chrono::steady_clock::now() < deadline) {
    sim::ipc::SimClient next{socket};
    place_freed = receive_until(next, [&] { return next.has_snapshots(); });
  }
  check(place_freed, "a subscriber that goes frees its place");
}

// A memfd holding `contents`, sealed if asked.
UniqueFd make_memfd(std::string_view contents, bool sealed) {
  UniqueFd fd{::memfd_create("asset", MFD_CLOEXEC | MFD_ALLOW_SEALING)};
  [[maybe_unused]] const ssize_t written = ::write(fd.get(), contents.data(), contents.size());
  if (sealed) {
    ::fcntl(fd.get(), F_ADD_SEALS, F_SEAL_WRITE | F_SEAL_SHRINK | F_SEAL_GROW);
  }
  return fd;
}

// Assets are uploaded as sealed memfds, named by their SHA-256, and fetched again.
void test_assets(const std::filesystem::path& socket) {
  const UniqueFd uploader = connect_to(socket);
  const auto upload = [&](std::uint32_t id, const UniqueFd& fd) {
    const sim_header request = header(SIM_CTL_SET_ASSET, id);
    const std::array fds{fd.get()};
    [[maybe_unused]] const ssize_t sent =
        sim::ipc::send_with_fds(uploader.get(), std::as_bytes(std::span{&request, 1}), fds);
    return receive_reply(uploader);
  };
  constexpr std::string_view contents = "not really a mesh";
  const sim::assets::AssetId id = sim::assets::sha256(std::as_bytes(std::span{contents}));
  const sim_ctl_reply added = upload(60, make_memfd(contents, true));
  check(added.status == SIM_OK && std::string_view{added.message} == sim::assets::to_string(id),
        "an asset is added, and named by its SHA-256");
  check(upload(61, make_memfd(contents, false)).status == SIM_INVALID, "an asset that could change is refused");
  check(upload(62, make_memfd(contents, true)).status == SIM_OK, "adding an asset again is no change");

  sim::ipc::SimClient viewer{socket};
  sim::assets::AssetId missing{};
  missing[0] = 1;
  viewer.request_asset(id);
  viewer.request_asset(missing);
  check(receive_until(viewer, [&] { return viewer.asset(id) != nullptr && viewer.asset(missing) != nullptr; }),
        "a viewer gets the assets it asks for, or hears they aren't there");
  const std::vector<std::byte>* fetched = viewer.asset(id);
  check(fetched != nullptr && std::ranges::equal(*fetched, std::as_bytes(std::span{contents})),
        "a fetched asset is what was added");
  check(viewer.asset(missing) != nullptr && viewer.asset(missing)->empty(), "a missing asset is empty");
}

std::optional<sim::ipc::Scene> get_scene(const UniqueFd& client, std::uint32_t id) {
  send_message(client, header(SIM_CTL_GET_SCENE, id));
  std::vector<std::byte> message(sim::ipc::max_message_size);
  pollfd entry{.fd = client.get(), .events = POLLIN, .revents = 0};
  if (::poll(&entry, 1, 2000) != 1) {
    return std::nullopt;
  }
  const ssize_t length = ::recv(client.get(), message.data(), message.size(), 0);
  if (length < static_cast<ssize_t>(sizeof(sim_header))) {
    return std::nullopt;
  }
  message.resize(static_cast<std::size_t>(length));
  const auto received = sim::ipc::read_as<sim_header>(message);
  if (received.type != SIM_VIEW_SCENE || received.id != id) {
    return std::nullopt;
  }
  return sim::ipc::decode_scene(message);
}

void test_scene(const std::filesystem::path& socket) {
  const UniqueFd client = connect_to(socket);

  // Answered requests are seen in the scene straight away.
  sim_ctl_set_obstacle obstacle{.header = header(SIM_CTL_SET_OBSTACLE, 40), .obstacle = {}};
  std::memcpy(obstacle.obstacle.name, "post", 4);
  obstacle.obstacle.shape = SIM_OBSTACLE_CYLINDER;
  obstacle.obstacle.position[0] = 2.0;
  obstacle.obstacle.size[0] = 0.2;
  obstacle.obstacle.size[2] = 3.0;
  obstacle.obstacle.mass = 3.0;
  send_message(client, obstacle);
  check(receive_reply(client).status == SIM_OK, "an obstacle is added");

  const std::optional<sim::ipc::Scene> scene = get_scene(client, 41);
  check(scene.has_value(), "the scene is answered with the request's id");
  if (!scene) {
    return;
  }
  check(scene->vehicles.size() == 1 && scene->vehicles[0].name == "alpha", "the scene has the vehicles");
  if (!scene->vehicles.empty()) {
    const sim::ipc::SceneVehicle& alpha = scene->vehicles[0];
    check(alpha.rotor_count == 4 && alpha.mass > 0.0 && alpha.arm_length > 0.0, "the scene has the vehicles' frames");
    check(alpha.controller_connected, "a built-in flight controller is always connected");
  }
  const auto post = std::ranges::find(scene->obstacles, "post", &sim::runtime::Obstacle::name);
  check(post != scene->obstacles.end(), "the scene has an obstacle as soon as its request is answered");
  if (post != scene->obstacles.end()) {
    check(post->shape == sim::runtime::ObstacleShape::cylinder && post->position.x == 2.0 && post->size.z == 3.0,
          "the scene has the obstacles' shapes, positions and sizes");
    check(post->mass == 3.0, "the scene has the obstacles' masses");
  }
}

// Vehicles are spawned from vehicle files, which the server checks before the
// simulation sees them.
void test_spawn(const std::filesystem::path& socket) {
  const UniqueFd client = connect_to(socket);
  const auto spawn = [&](std::uint32_t id, std::string vehicle) {
    const std::vector<std::byte> message = sim::ipc::encode_spawn(
        id, {.name = "bravo", .position = {0.0, 3.0, 0.0}, .yaw = 0.0, .vehicle = std::move(vehicle)});
    ::send(client.get(), message.data(), message.size(), MSG_NOSIGNAL);
    return receive_reply(client);
  };
  sim::SymmetricFrame hexarotor;
  hexarotor.rotor_count = 6;
  check(spawn(50, sim::files::write_vehicle(sim::make_multirotor(hexarotor))).status == SIM_OK,
        "a vehicle is spawned from a vehicle file");
  const std::optional<sim::ipc::Scene> scene = get_scene(client, 51);
  const bool spawned = scene && std::ranges::any_of(scene->vehicles, [](const sim::ipc::SceneVehicle& vehicle) {
                         return vehicle.name == "bravo" && vehicle.rotor_count == 6;
                       });
  check(spawned, "the spawned vehicle is the one in its file");

  const sim_ctl_reply refused = spawn(52, R"(<vehicle xmlns="urn:multirotor-sim:1"><body/></vehicle>)");
  check(refused.status == SIM_INVALID && std::string_view{refused.message}.contains("line 1"),
        "an invalid vehicle file is refused, saying where");

  std::vector<std::byte> truncated =
      sim::ipc::encode_spawn(53, {.name = "charlie", .position = {}, .yaw = 0.0, .vehicle = "<vehicle/>"});
  truncated.pop_back();
  ::send(client.get(), truncated.data(), truncated.size(), MSG_NOSIGNAL);
  check(receive_reply(client).status == SIM_INVALID, "a spawn request shorter than its vehicle file is refused");

  sim_ctl_remove_vehicle remove{.header = header(SIM_CTL_REMOVE_VEHICLE, 54), .name = {}};
  std::memcpy(remove.name, "bravo", 5);
  send_message(client, remove);
  check(receive_reply(client).status == SIM_OK, "the spawned vehicle is removed");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::println(stderr, "usage: sim-server-test <directory>");
    return EXIT_FAILURE;
  }
  const std::filesystem::path socket = std::filesystem::path{argv[1]} / "sim.sock";

  sim::runtime::SimRunner runner{0.001, 1, [](const auto&) { return std::make_unique<IdleController>(); },
                                 sim::runtime::AsFastAsPossible{}};
  runner.add_vehicle({.name = "alpha", .model = sim::make_multirotor({}), .initial_state = {}});
  runner.set_terrain(make_terrain());
  sim::ipc::AssetStore assets;
  const sim::ipc::SimServer server{socket, runner, assets};
  {
    const std::jthread simulation{[&runner](std::stop_token stop) { runner.run(stop); }};
    test_drawings(server, socket);
    test_subscriber(socket);
    test_snapshots(socket);
    test_assets(socket);
    test_scene(socket);
    test_spawn(socket);
    test_requests(socket);
  }
  const sim::runtime::Snapshot& last = runner.latest();
  check(last.paused, "the simulation was paused");
  const auto& obstacles = last.obstacles->obstacles;
  const auto post = std::ranges::find(obstacles, "post", &sim::runtime::Obstacle::name);
  check(last.obstacle_poses.size() == obstacles.size() && post != obstacles.end(),
        "snapshots have a pose for every obstacle");
  if (post != obstacles.end() && last.obstacle_poses.size() == obstacles.size()) {
    const sim::Pose& pose = last.obstacle_poses[static_cast<std::size_t>(post - obstacles.begin())];
    check(std::abs(pose.position.x - 2.0) < 0.01 && std::abs(pose.position.z) < 0.01,
          "a pushable obstacle's pose is where it is");
  }

  if (failures == 0) {
    std::println("All simulator socket checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
