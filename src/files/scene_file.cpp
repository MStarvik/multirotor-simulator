#include "files/scene_file.hpp"

#include <algorithm>
#include <charconv>
#include <format>
#include <stdexcept>
#include <string>

#include "files/vehicle_file.hpp"
#include "files/xml.hpp"

namespace sim::files {
namespace {

using xml::Attributes;

std::string read_name(Attributes& attributes) {
  const std::string name{attributes.required_text("name")};
  if (!runtime::is_valid_name(name)) {
    attributes.fail(std::format("invalid name '{}'; use up to {} letters, digits, '-', '_' and '.', not starting "
                                "with '.'",
                                name, runtime::max_name_length));
  }
  return name;
}

runtime::VehicleSpec read_vehicle(const xml::Document& document, pugi::xml_node node,
                                  const std::filesystem::path& directory, SceneFile& scene) {
  Attributes attributes{document, node};
  runtime::VehicleSpec vehicle{.name = read_name(attributes), .model = {}, .initial_state = {}};
  vehicle.initial_state.position = attributes.vec3("position").value_or(Vec3{});
  if (vehicle.initial_state.position.z > 0.0) {
    attributes.fail("a vehicle can't start below the ground; down is +z");
  }
  vehicle.initial_state.attitude = from_euler({.yaw = attributes.number("yaw").value_or(0.0)});
  const auto file = attributes.text("file");
  attributes.finish();

  if (file && !document.children(node).empty()) {
    attributes.fail("takes either a file or the vehicle's elements, not both");
  }
  Vehicle read = file ? load_vehicle(directory / *file) : detail::read_vehicle(document, node, &directory);
  vehicle.model = std::move(read.model);
  vehicle.visual = read.visual;
  scene.assets.merge(read.assets);
  return vehicle;
}

runtime::Obstacle read_obstacle(const xml::Document& document, pugi::xml_node node) {
  Attributes attributes{document, node};
  runtime::Obstacle obstacle;
  obstacle.name = read_name(attributes);
  obstacle.position = attributes.vec3("position").value_or(Vec3{});
  obstacle.yaw = attributes.number("yaw").value_or(0.0);
  const std::string_view shape = attributes.required_text("shape");
  if (shape == "box") {
    obstacle.shape = runtime::ObstacleShape::box;
    obstacle.size = attributes.required_vec3("size");
  } else if (shape == "cylinder") {
    obstacle.shape = runtime::ObstacleShape::cylinder;
    obstacle.size = {attributes.required_number("diameter"), 0.0, attributes.required_number("height")};
  } else {
    attributes.fail("shape must be box or cylinder");
  }
  if (const auto color = attributes.vec3("color")) {
    obstacle.color = {static_cast<float>(color->x), static_cast<float>(color->y), static_cast<float>(color->z)};
  }
  obstacle.mass = attributes.number("mass").value_or(0.0);
  attributes.finish();
  if (obstacle.mass < 0.0) {
    attributes.fail("an obstacle's mass can't be negative; 0 fixes it in place");
  }

  const Vec3& size = obstacle.size;
  if (size.x <= 0.0 || size.z <= 0.0 || (obstacle.shape == runtime::ObstacleShape::box && size.y <= 0.0)) {
    attributes.fail("an obstacle's size must be positive");
  }
  return obstacle;
}

runtime::Terrain read_terrain(const xml::Document& document, pugi::xml_node node,
                              const std::filesystem::path& directory) {
  Attributes attributes{document, node};
  runtime::Terrain terrain;
  TerrainGeometry& geometry = terrain.geometry;
  const std::filesystem::path file = directory / attributes.required_text("file");
  const auto size = attributes.vec2("size");
  if (!size) {
    attributes.fail("needs a size attribute");
  }
  geometry.length = (*size)[0];
  geometry.width = (*size)[1];
  if (const auto center = attributes.vec2("center")) {
    geometry.north = (*center)[0];
    geometry.east = (*center)[1];
  }
  if (const auto color = attributes.vec3("color")) {
    terrain.color = {static_cast<float>(color->x), static_cast<float>(color->y), static_cast<float>(color->z)};
  }
  attributes.finish();
  if (!(geometry.length > 0.0) || !(geometry.width > 0.0)) {
    attributes.fail("terrain's size must be positive");
  }

  try {
    parse_heights(read_file(file), geometry);
  } catch (const std::invalid_argument& error) {
    attributes.fail(std::format("{}: {}", file.native(), error.what()));
  }
  return terrain;
}

}  // namespace

void parse_heights(std::string_view text, TerrainGeometry& terrain) {
  terrain.rows = 0;
  terrain.columns = 0;
  terrain.heights.clear();
  std::size_t line_number = 0;
  while (!text.empty()) {
    ++line_number;
    const std::size_t end = std::min(text.find('\n'), text.size());
    const std::string_view line = text.substr(0, end);
    text.remove_prefix(std::min(end + 1, text.size()));

    const auto fail = [&](std::string_view what) {
      throw std::invalid_argument{std::format("line {}: {}", line_number, what)};
    };
    const auto is_space = [](char c) { return c == ' ' || c == '\t' || c == '\r'; };
    std::size_t columns = 0;
    std::size_t i = 0;
    while (true) {
      while (i < line.size() && is_space(line[i])) {
        ++i;
      }
      if (i == line.size() || (columns == 0 && line[i] == '#')) {
        break;
      }
      std::size_t number_end = i;
      while (number_end < line.size() && !is_space(line[number_end])) {
        ++number_end;
      }
      double height = 0.0;
      const auto [parsed_end, error] = std::from_chars(line.data() + i, line.data() + number_end, height);
      if (error != std::errc{} || parsed_end != line.data() + number_end || !std::isfinite(height)) {
        fail(std::format("\"{}\" isn't a number", line.substr(i, number_end - i)));
      }
      if (height < 0.0) {
        fail("heights can't be negative: terrain lies on the ground");
      }
      terrain.heights.push_back(height);
      ++columns;
      i = number_end;
    }
    if (columns == 0) {
      continue;
    }
    if (terrain.rows > 0 && columns != terrain.columns) {
      fail(std::format("a row of {} heights, after rows of {}", columns, terrain.columns));
    }
    terrain.columns = columns;
    ++terrain.rows;
    if (terrain.rows > max_terrain_samples || terrain.columns > max_terrain_samples) {
      fail(std::format("terrain has at most {} rows and columns", max_terrain_samples));
    }
  }
  if (terrain.rows < 2 || terrain.columns < 2) {
    throw std::invalid_argument{"terrain needs at least 2 rows and columns of heights"};
  }
}

SceneFile parse_scene(std::string_view text, const std::filesystem::path& directory) {
  const xml::Document document{text, "scene"};
  Attributes{document, document.root()}.finish();
  SceneFile scene;
  for (const pugi::xml_node child : document.children(document.root())) {
    const std::string_view name = child.name();
    if (name == "vehicle") {
      runtime::VehicleSpec vehicle = read_vehicle(document, child, directory, scene);
      if (std::ranges::contains(scene.vehicles, vehicle.name, &runtime::VehicleSpec::name)) {
        document.fail(child, std::format("there are two vehicles named '{}'", vehicle.name));
      }
      scene.vehicles.push_back(std::move(vehicle));
    } else if (name == "obstacle") {
      runtime::Obstacle obstacle = read_obstacle(document, child);
      if (std::ranges::contains(scene.obstacles, obstacle.name, &runtime::Obstacle::name)) {
        document.fail(child, std::format("there are two obstacles named '{}'", obstacle.name));
      }
      scene.obstacles.push_back(std::move(obstacle));
    } else if (name == "terrain") {
      if (scene.terrain) {
        document.fail(child, "a scene has at most one <terrain>");
      }
      scene.terrain = read_terrain(document, child, directory);
    } else {
      document.fail(child, "a <scene> has <vehicle>, <obstacle> and <terrain> elements");
    }
  }
  return scene;
}

SceneFile load_scene(const std::filesystem::path& path) {
  const std::string text = read_file(path);
  try {
    return parse_scene(text, path.parent_path());
  } catch (const std::invalid_argument& error) {
    throw std::invalid_argument{std::format("{}: {}", path.native(), error.what())};
  }
}

}  // namespace sim::files
