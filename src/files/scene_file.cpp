#include "files/scene_file.hpp"

#include <algorithm>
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
                                  const std::filesystem::path& directory) {
  Attributes attributes{document, node};
  runtime::VehicleSpec vehicle{.name = read_name(attributes), .model = {}, .initial_state = {}};
  vehicle.initial_state.position = attributes.vec3("position").value_or(Vec3{});
  if (vehicle.initial_state.position.z > 0.0) {
    attributes.fail("a vehicle can't start below the ground; down is +z");
  }
  vehicle.initial_state.attitude = from_euler({.yaw = attributes.number("yaw").value_or(0.0)});
  const auto file = attributes.text("file");
  attributes.finish();

  if (file) {
    if (!document.children(node).empty()) {
      attributes.fail("takes either a file or the vehicle's elements, not both");
    }
    vehicle.model = load_vehicle(directory / *file);
  } else {
    vehicle.model = detail::read_vehicle(document, node);
  }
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
  attributes.finish();

  const Vec3& size = obstacle.size;
  if (size.x <= 0.0 || size.z <= 0.0 || (obstacle.shape == runtime::ObstacleShape::box && size.y <= 0.0)) {
    attributes.fail("an obstacle's size must be positive");
  }
  return obstacle;
}

}  // namespace

SceneFile parse_scene(std::string_view text, const std::filesystem::path& directory) {
  const xml::Document document{text, "scene"};
  Attributes{document, document.root()}.finish();
  SceneFile scene;
  for (const pugi::xml_node child : document.children(document.root())) {
    const std::string_view name = child.name();
    if (name == "vehicle") {
      runtime::VehicleSpec vehicle = read_vehicle(document, child, directory);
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
    } else {
      document.fail(child, "a <scene> has <vehicle> and <obstacle> elements");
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
