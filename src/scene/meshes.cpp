#include "scene/meshes.hpp"

#include <array>
#include <variant>

#include "assets/geometry.hpp"

namespace sim::scene {
namespace {

using render::Color;
using render::Mesh;
using namespace assets;

constexpr std::array ground_colors{Color{0.20f, 0.26f, 0.18f}, Color{0.30f, 0.37f, 0.26f}};

Vec3 to_vec3(const ipc::Float3& v) { return {v[0], v[1], v[2]}; }

}  // namespace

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
