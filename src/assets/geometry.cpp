#include "assets/geometry.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <utility>

namespace sim::assets {
namespace {

using render::Color;
using render::Mesh;

std::array<float, 3> to_float(const Vec3& v) {
  return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

}  // namespace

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
  // The bottom too, which shows once a pushable cylinder tips over. Facing down.
  const std::size_t bottom = mesh.vertices.size();
  add_disc(mesh, base_center, radius, color);
  for (std::size_t i = bottom; i < mesh.vertices.size(); ++i) {
    mesh.vertices[i].normal[2] = -mesh.vertices[i].normal[2];
  }
}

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

}  // namespace sim::assets
