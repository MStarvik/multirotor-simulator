#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <print>
#include <stdexcept>
#include <stop_token>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "app/setup.hpp"
#include "ipc/scene_objects.hpp"
#include "ipc/socket_directory.hpp"
#include "ipc/sim_server.hpp"
#include "recorder/video_encoder.hpp"
#include "render/offscreen_renderer.hpp"
#include "render/vulkan_context.hpp"
#include "runtime/options.hpp"
#include "runtime/sim_runner.hpp"
#include "scene/scene_view.hpp"
#include "sim/multirotor.hpp"

// Records a flight to a video file, rendered offscreen: no window, compositor or
// display needed. Frames are taken at fixed intervals of simulated time, so the
// video plays back in real time however long it took to make. Like the simulator,
// every vehicle waits for an external flight controller on its SITL socket, such as
// multirotor-sim-pilot --demo. Shows drawings from the simulator socket like the
// viewer.

namespace {

using namespace sim;

int record(const runtime::Options& options) {
  if (options.output.empty()) {
    throw std::invalid_argument{"--output is required (see --help)"};
  }

  files::SceneFile scene_file = app::read_scene(options);
  const ipc::SocketDirectory sockets{options.socket_directory};
  runtime::SimRunner runner = app::make_runner(options, sockets, runtime::AsFastAsPossible{});
  ipc::AssetStore assets;
  const ipc::SimServer server{sockets.sim_socket(), runner, assets};
  // After the simulator socket, so that a flight controller that is already
  // waiting finds it as soon as its SITL socket accepts it.
  app::add_scene(std::move(scene_file), runner, assets);

  // The recorder draws what a viewer would, with the assets from its own store.
  ipc::ObjectMaker objects{assets};
  std::map<assets::AssetId, std::vector<std::byte>> fetched;
  const auto asset = [&](const assets::AssetId& id) -> const std::vector<std::byte>* {
    auto found = fetched.find(id);
    if (found == fetched.end()) {
      std::optional<std::vector<std::byte>> contents = assets.read(id);
      if (!contents) {
        return nullptr;
      }
      found = fetched.emplace(id, std::move(*contents)).first;
    }
    return &found->second;
  };

  scene::SceneView scene{
      {.mode = options.camera, .distance = options.camera_distance, .position = options.camera_position}};
  const render::VulkanContext vulkan;
  render::OffscreenRenderer renderer{vulkan, {.width = options.width, .height = options.height},
                                     options.msaa_samples, scene.meshes()};
  recorder::VideoEncoder encoder{options.output, options.width, options.height, options.frame_rate};

  const double duration = options.duration.value_or(10.0);
  const auto frame_count = static_cast<std::uint64_t>(std::llround(duration * options.frame_rate));
  const auto wall_start = std::chrono::steady_clock::now();
  for (std::uint64_t frame = 0; frame < frame_count; ++frame) {
    runner.run(std::stop_token{}, static_cast<double>(frame) / options.frame_rate);
    scene.update_drawings(server.drawings());
    const runtime::Snapshot& snapshot = runner.latest();
    if (scene.update_meshes(objects.objects(snapshot), asset)) {
      renderer.set_meshes(scene.meshes());
    }
    const auto& vehicles = snapshot.roster->vehicles;
    const auto follow = static_cast<std::size_t>(
        std::ranges::find(vehicles, options.follow, &runtime::VehicleSpec::name) - vehicles.begin());
    encoder.write(renderer.render(scene.frame(snapshot, follow < vehicles.size() ? follow : 0, options.width,
                                              options.height)));
  }
  encoder.finish();

  const std::chrono::duration<double> wall_time = std::chrono::steady_clock::now() - wall_start;
  std::println("Wrote {} frames ({:.1f} s at {} fps, {}×{}, {}× MSAA) to {} in {:.1f} s", frame_count,
               duration, options.frame_rate, options.width, options.height, renderer.msaa_samples(),
               options.output.native(), wall_time.count());
  return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  // If ffmpeg exits early, writing to it should fail with EPIPE, not kill us.
  std::signal(SIGPIPE, SIG_IGN);
  try {
    const auto options = runtime::parse_options({argv, static_cast<std::size_t>(argc)});
    return options ? record(*options) : EXIT_SUCCESS;
  } catch (const std::exception& error) {
    std::println(stderr, "error: {}", error.what());
    return EXIT_FAILURE;
  }
}
