#pragma once

#include "ipc/messages.hpp"
#include "runtime/sim_runner.hpp"
#include "render/scene.hpp"
#include "sim/multirotor.hpp"

namespace sim::scene {

// A simple model of the vehicle in its body frame: a body with an orange nose,
// arms, motors, and propeller discs that are orange at the front and blue at the
// back, so the heading is obvious from any angle.
[[nodiscard]] render::Mesh make_multirotor_mesh(const MultirotorModel& model);

// The mesh with its colors washed out to grey, for something inactive.
[[nodiscard]] render::Mesh greyed(render::Mesh mesh);

// A checkered square in the plane z = 0, centered on the origin.
[[nodiscard]] render::Mesh make_ground_mesh(double tile_size, int tiles_per_side);

// An obstacle in its own frame: the center of its base at the origin, its length
// along x. Drawn at its pose.
[[nodiscard]] render::Mesh make_obstacle_mesh(const runtime::Obstacle& obstacle);

// World-space geometry for the terrain, leaving out what lies flat on the ground.
[[nodiscard]] render::Mesh make_terrain_mesh(const runtime::Terrain& terrain);

// World-space geometry for drawings received from other processes: markers become
// diamonds with a line down to the ground, paths become chains of thin beams.
[[nodiscard]] render::Mesh make_drawings_mesh(const ipc::VizScene& scene);

}  // namespace sim::scene
