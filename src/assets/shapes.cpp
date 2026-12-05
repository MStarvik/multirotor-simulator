#include "assets/shapes.hpp"

#include <cmath>

#include "assets/geometry.hpp"

namespace sim::assets {
namespace {

using render::Color;
using render::Mesh;

constexpr Color body_color{0.12f, 0.12f, 0.14f};
constexpr Color arm_color{0.35f, 0.35f, 0.38f};
constexpr Color front_color{0.95f, 0.35f, 0.05f};
constexpr Color back_color{0.10f, 0.35f, 0.85f};
constexpr Color side_color{0.75f, 0.75f, 0.75f};
constexpr Color white{1.0f, 1.0f, 1.0f};

}  // namespace

Mesh make_multirotor_mesh(const MultirotorModel& model) {
  Mesh mesh;
  const FrameGeometry& geometry = model.geometry;
  add_box(mesh, {}, geometry.hub_half_extents, 0.0, body_color);
  add_box(mesh, {0.085, 0.0, 0.0}, {0.015, 0.02, 0.012}, 0.0, front_color);  // Nose.

  for (const Rotor& rotor : model.rotors) {
    const Vec3& p = rotor.position;
    const double reach = std::hypot(p.x, p.y);
    add_box(mesh, {0.5 * p.x, 0.5 * p.y, 0.5 * p.z}, {0.5 * reach, geometry.arm_half_width, geometry.arm_half_width}, std::atan2(p.y, p.x),
            arm_color);
    add_box(mesh, p, {0.014, 0.014, 0.015}, 0.0, body_color);  // Motor.

    constexpr double side_tolerance = 1e-6;
    const Color& disc_color = p.x > side_tolerance    ? front_color
                              : p.x < -side_tolerance ? back_color
                                                      : side_color;
    add_disc(mesh, p + Vec3{0.0, 0.0, -geometry.propeller_height}, model.propulsion.propeller_radius,
             disc_color);  // Up is -z.
  }
  return mesh;
}

Mesh make_unit_box_mesh() {
  Mesh mesh;
  add_box(mesh, {0.0, 0.0, -0.5}, {0.5, 0.5, 0.5}, 0.0, white);  // Up is -z.
  return mesh;
}

Mesh make_unit_cylinder_mesh() {
  Mesh mesh;
  add_cylinder(mesh, {}, 0.5, 1.0, white);
  return mesh;
}

Mesh make_terrain_mesh(const TerrainGeometry& grid, const Color& color) {
  Mesh mesh;
  const auto corner = [&](std::size_t row, std::size_t column) {
    return Vec3{grid.sample_north(row), grid.sample_east(column), -grid.height(row, column)};  // Up is -z.
  };
  // Wound like the ground, and split along the same diagonal as the physics.
  const auto add = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
    if (a.z == 0.0 && b.z == 0.0 && c.z == 0.0) {
      return;  // The ground already shows there; drawing it twice would flicker.
    }
    add_triangle(mesh, a, b, c, -normalized(cross(b - a, c - a)), color);
  };
  for (std::size_t row = 0; row + 1 < grid.rows; ++row) {
    for (std::size_t column = 0; column + 1 < grid.columns; ++column) {
      const Vec3 north_west = corner(row, column);
      const Vec3 north_east = corner(row, column + 1);
      const Vec3 south_west = corner(row + 1, column);
      const Vec3 south_east = corner(row + 1, column + 1);
      add(south_west, north_west, north_east);
      add(south_west, north_east, south_east);
    }
  }
  return mesh;
}

}  // namespace sim::assets
