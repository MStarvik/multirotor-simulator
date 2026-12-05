#pragma once

#include "files/scene_file.hpp"
#include "ipc/asset_store.hpp"
#include "ipc/socket_directory.hpp"
#include "runtime/options.hpp"
#include "runtime/sim_runner.hpp"

// Puts together what the programs share: the simulation, the flight controllers it
// makes for its vehicles, and the scene the options ask for.

namespace sim::app {

// A runner without vehicles yet. Each vehicle waits for an external flight
// controller on its SITL socket in `sockets`.
[[nodiscard]] runtime::SimRunner make_runner(const runtime::Options& options, const ipc::SocketDirectory& sockets,
                                             runtime::ClockPolicy clock);

// The options' scene file, or an empty scene without one. Throws
// std::invalid_argument for an invalid scene, or for --vehicle, which is for pilots,
// and std::runtime_error for a scene that can't be read.
[[nodiscard]] files::SceneFile read_scene(const runtime::Options& options);

// Adds a scene's assets to `assets`, and its terrain, obstacles and vehicles to a
// runner that isn't running yet.
void add_scene(files::SceneFile scene, runtime::SimRunner& runner, ipc::AssetStore& assets);

}  // namespace sim::app
