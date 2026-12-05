#include "app/setup.hpp"

#include <memory>
#include <stdexcept>
#include <utility>

#include "ipc/sitl_controller.hpp"

namespace sim::app {

runtime::SimRunner make_runner(const runtime::Options& options, const ipc::SocketDirectory& sockets,
                               runtime::ClockPolicy clock) {
  const double step_size = options.step_size;
  auto make_controller = [&sockets, step_size](const runtime::VehicleSpec& spec)
      -> std::unique_ptr<runtime::FlightController> {
    return std::make_unique<ipc::SitlController>(spec.name, spec.model, step_size,
                                                 sockets.vehicle_socket(spec.name));
  };
  return runtime::SimRunner{step_size, options.seed, std::move(make_controller), clock};
}

files::SceneFile read_scene(const runtime::Options& options) {
  if (!options.vehicles.empty()) {
    throw std::invalid_argument{
        "--vehicle names a vehicle for a pilot to fly; the simulator takes its vehicles from a --scene, or from "
        "multirotor-sim-ctl spawn"};
  }
  return options.scene.empty() ? files::SceneFile{} : files::load_scene(options.scene);
}

void add_scene(files::SceneFile scene, runtime::SimRunner& runner, ipc::AssetStore& assets) {
  for (const auto& [id, contents] : scene.assets) {
    assets.add(contents);
  }
  // Terrain and obstacles first, so that a vehicle placed in them is lifted onto
  // them, and terrain before obstacles, so that a reset adds them in the same order.
  if (scene.terrain) {
    runner.set_terrain(*scene.terrain);
  }
  for (const runtime::Obstacle& obstacle : scene.obstacles) {
    runner.add_obstacle(obstacle);
  }
  for (runtime::VehicleSpec& vehicle : scene.vehicles) {
    runner.add_vehicle(std::move(vehicle));
  }
}

}  // namespace sim::app
