#include "scene/meshes.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <utility>
#include <variant>

namespace sim::scene {
namespace {

using render::Color;
using render::Mesh;

constexpr Color body_color{0.12f, 0.12f, 0.14f};
constexpr Color arm_color{0.35f, 0.35f, 0.38f};
constexpr Color front_color{0.95f, 0.35f, 0.05f};
constexpr Color back_color{0.10f, 0.35f, 0.85f};
constexpr Color side_color{0.75f, 0.75f, 0.75f};
constexpr std::array ground_colors{Color{0.20f, 0.26f, 0.18f}, Color{0.30f, 0.37f, 0.26f}};

std::array<float, 3> to_float(const Vec3& v) {
  return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

void add_triangle(Mesh& mesh, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& normal,
                  const Color& color) {
  for (const Vec3& corner : {a, b, c}) {
    mesh.vertices.push_back({.position = to_float(corner), .normal = to_float(normal), .color = color});
  }
}

void add_quad(Mesh& mesh, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
              const Vec3& normal, const Color& color) {
  add_triangle(mesh, a, b, c, normal, color);
  add_triangle(mesh, a, c, d, normal, color);
}

// A box with the given half extents, rotated by yaw about z and moved to center.
void add_box(Mesh& mesh, const Vec3& center, const Vec3& half_extents, double yaw, const Color& color) {
  const Quat rotation = from_euler({.yaw = yaw});
  const auto place = [&](const Vec3& local) { return center + rotate(rotation, local); };

  struct Face {
    Vec3 normal;
    Vec3 u;
    Vec3 v;
  };
  constexpr std::array faces{
      Face{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, Face{{-1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
      Face{{0, 1, 0}, {1, 0, 0}, {0, 0, 1}}, Face{{0, -1, 0}, {1, 0, 0}, {0, 0, 1}},
      Face{{0, 0, 1}, {1, 0, 0}, {0, 1, 0}}, Face{{0, 0, -1}, {1, 0, 0}, {0, 1, 0}},
  };
  for (const Face& face : faces) {
    const Vec3 n = cwise_mul(face.normal, half_extents);
    const Vec3 u = cwise_mul(face.u, half_extents);
    const Vec3 v = cwise_mul(face.v, half_extents);
    add_quad(mesh, place(n - u - v), place(n + u - v), place(n + u + v), place(n - u + v),
             rotate(rotation, face.normal), color);
  }
}

// A flat disc in a plane of constant z.
void add_disc(Mesh& mesh, const Vec3& center, double radius, const Color& color) {
  constexpr int segments = 32;
  const Vec3 up{0.0, 0.0, -1.0};
  for (int i = 0; i < segments; ++i) {
    const double a0 = 2.0 * std::numbers::pi * i / segments;
    const double a1 = 2.0 * std::numbers::pi * (i + 1) / segments;
    add_triangle(mesh, center, center + radius * Vec3{std::cos(a0), std::sin(a0), 0.0},
                 center + radius * Vec3{std::cos(a1), std::sin(a1), 0.0}, up, color);
  }
}

// An upright cylinder standing on base_center, with a top but no bottom.
void add_cylinder(Mesh& mesh, const Vec3& base_center, double radius, double height, const Color& color) {
  constexpr int segments = 32;
  const Vec3 top{0.0, 0.0, -height};  // Up is -z.
  for (int i = 0; i < segments; ++i) {
    const double a0 = 2.0 * std::numbers::pi * i / segments;
    const double a1 = 2.0 * std::numbers::pi * (i + 1) / segments;
    const Vec3 r0 = radius * Vec3{std::cos(a0), std::sin(a0), 0.0};
    const Vec3 r1 = radius * Vec3{std::cos(a1), std::sin(a1), 0.0};
    // Flat shading per segment, facing out through its middle.
    const double middle = 0.5 * (a0 + a1);
    add_quad(mesh, base_center + r0, base_center + r1, base_center + r1 + top, base_center + r0 + top,
             {std::cos(middle), std::sin(middle), 0.0}, color);
  }
  add_disc(mesh, base_center + top, radius, color);
}

// A square beam from a to b, without end caps.
void add_beam(Mesh& mesh, const Vec3& a, const Vec3& b, double width, const Color& color) {
  const Vec3 along = b - a;
  const double length = norm(along);
  if (length < 1e-9) {
    return;
  }
  const Vec3 axis = along / length;
  // Any vector not parallel to the axis gives a perpendicular pair.
  const Vec3 helper = std::abs(axis.z) < 0.9 ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
  const Vec3 u = normalized(cross(axis, helper));
  const Vec3 v = cross(axis, u);
  const double half = 0.5 * width;
  for (const auto& [side, offset] : {std::pair{u, v}, std::pair{v, -u}, std::pair{-u, -v}, std::pair{-v, u}}) {
    const Vec3 edge0 = half * (side - offset);
    const Vec3 edge1 = half * (side + offset);
    add_quad(mesh, a + edge0, b + edge0, b + edge1, a + edge1, side, color);
  }
}

// An octahedron: the six points at the given radius along each axis.
void add_diamond(Mesh& mesh, const Vec3& center, double radius, const Color& color) {
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) {
      for (const double sz : {-1.0, 1.0}) {
        const Vec3 x{sx * radius, 0.0, 0.0};
        const Vec3 y{0.0, sy * radius, 0.0};
        const Vec3 z{0.0, 0.0, sz * radius};
        add_triangle(mesh, center + x, center + y, center + z, normalized(Vec3{sx, sy, sz}), color);
      }
    }
  }
}

Vec3 to_vec3(const ipc::Float3& v) { return {v[0], v[1], v[2]}; }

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

Mesh make_ground_mesh(double tile_size, int tiles_per_side) {
  Mesh mesh;
  const Vec3 up{0.0, 0.0, -1.0};
  const double origin = -0.5 * tile_size * tiles_per_side;
  for (int i = 0; i < tiles_per_side; ++i) {
    for (int j = 0; j < tiles_per_side; ++j) {
      const double x = origin + tile_size * i;
      const double y = origin + tile_size * j;
      add_quad(mesh, {x, y, 0.0}, {x + tile_size, y, 0.0}, {x + tile_size, y + tile_size, 0.0},
               {x, y + tile_size, 0.0}, up, ground_colors[static_cast<std::size_t>((i + j) % 2)]);
    }
  }
  return mesh;
}

Mesh make_obstacles_mesh(const runtime::Obstacles& obstacles) {
  Mesh mesh;
  for (const runtime::Obstacle& obstacle : obstacles.obstacles) {
    const Color color{obstacle.color[0], obstacle.color[1], obstacle.color[2]};
    const Vec3& size = obstacle.size;
    switch (obstacle.shape) {
      case runtime::ObstacleShape::box:
        add_box(mesh, obstacle.position + Vec3{0.0, 0.0, -0.5 * size.z}, 0.5 * size, obstacle.yaw, color);
        break;
      case runtime::ObstacleShape::cylinder:
        add_cylinder(mesh, obstacle.position, 0.5 * size.x, size.z, color);
        break;
    }
  }
  return mesh;
}

Mesh make_terrain_mesh(const runtime::Terrain& terrain) {
  Mesh mesh;
  const TerrainGeometry& grid = terrain.geometry;
  const Color color{terrain.color[0], terrain.color[1], terrain.color[2]};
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

Mesh make_drawings_mesh(const ipc::VizScene& scene) {
  Mesh mesh;
  for (const auto& [id, drawing] : scene.drawings) {
    if (const auto* marker = std::get_if<ipc::VizMarker>(&drawing)) {
      const Vec3 position = to_vec3(marker->position);
      add_diamond(mesh, position, 0.5 * marker->size, marker->color);
      if (position.z < 0.0) {  // Above the ground (up is -z).
        add_beam(mesh, position, {position.x, position.y, 0.0}, 0.1 * marker->size, marker->color);
      }
    } else if (const auto* path = std::get_if<ipc::VizPath>(&drawing)) {
      for (std::size_t i = 1; i < path->points.size(); ++i) {
        add_beam(mesh, to_vec3(path->points[i - 1]), to_vec3(path->points[i]), path->width, path->color);
      }
    }
  }
  return mesh;
}

render::Mesh greyed(render::Mesh mesh) {
  constexpr float grey = 0.85f;  // How far towards grey, from 0 (unchanged) to 1.
  for (render::Vertex& vertex : mesh.vertices) {
    render::Color& c = vertex.color;
    const float luminance = 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2];
    for (float& channel : c) {
      channel += grey * (luminance - channel);
    }
  }
  return mesh;
}

}  // namespace sim::scene
