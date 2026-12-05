#pragma once

// The meshes of the simulator's built-in assets.

#include "render/scene.hpp"
#include "sim/multirotor.hpp"
#include "sim/terrain.hpp"

namespace sim::assets {

// A simple model of a vehicle in its body frame: a body with an orange nose, arms,
// motors, and propeller discs that are orange at the front and blue at the back, so
// the heading is obvious from any angle. For a vehicle without a visual mesh of its
// own.
[[nodiscard]] render::Mesh make_multirotor_mesh(const MultirotorModel& model);

// White, and 1 m in each dimension, standing on the origin: a box along x, y and z,
// and an upright cylinder of diameter 1. Obstacles scale and tint them.
[[nodiscard]] render::Mesh make_unit_box_mesh();
[[nodiscard]] render::Mesh make_unit_cylinder_mesh();

// The terrain in the world frame, leaving out what lies flat on the ground.
[[nodiscard]] render::Mesh make_terrain_mesh(const TerrainGeometry& terrain, const render::Color& color);

}  // namespace sim::assets
