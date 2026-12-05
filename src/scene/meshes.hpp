#pragma once

#include "ipc/messages.hpp"
#include "runtime/sim_runner.hpp"
#include "render/scene.hpp"

namespace sim::scene {

// The mesh with its colors washed out to grey, for something inactive.
[[nodiscard]] render::Mesh greyed(render::Mesh mesh);

// A checkered square in the plane z = 0, centered on the origin.
[[nodiscard]] render::Mesh make_ground_mesh(double tile_size, int tiles_per_side);

// World-space geometry for drawings received from other processes: markers become
// diamonds with a line down to the ground, paths become chains of thin beams.
[[nodiscard]] render::Mesh make_drawings_mesh(const ipc::VizScene& scene);

}  // namespace sim::scene
