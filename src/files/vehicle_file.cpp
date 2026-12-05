#include "files/vehicle_file.hpp"

#include <array>
#include <format>
#include <fstream>
#include <iterator>
#include <variant>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>

namespace sim::files {
namespace {

constexpr std::size_t max_asset_file_size = std::size_t{64} << 20;  // As the simulator takes.

using xml::Attributes;
using xml::format_number;
using xml::format_vec3;

void read_body(Attributes attributes, BodyParams& body) {
  body.mass = attributes.required_number("mass");
  body.inertia = attributes.required_vec3("inertia");
  body.linear_drag = attributes.number("linear_drag").value_or(0.0);
  body.angular_drag = attributes.number("angular_drag").value_or(0.0);
  attributes.finish();
}

void read_propulsion(Attributes attributes, PropulsionParams& propulsion) {
  propulsion.thrust_coefficient = attributes.required_number("thrust_coefficient");
  propulsion.torque_coefficient = attributes.required_number("torque_coefficient");
  propulsion.max_rotor_speed = attributes.required_number("max_rotor_speed");
  propulsion.motor_time_constant = attributes.required_number("motor_time_constant");
  propulsion.propeller_radius = attributes.required_number("propeller_radius");
  attributes.finish();
}

Rotor read_rotor(Attributes attributes) {
  Rotor rotor{.position = attributes.required_vec3("position"), .spin = 0.0};
  const std::string_view spin = attributes.required_text("spin");
  if (spin == "cw") {
    rotor.spin = 1.0;
  } else if (spin == "ccw") {
    rotor.spin = -1.0;
  } else {
    attributes.fail("spin must be cw or ccw (seen from above)");
  }
  attributes.finish();
  return rotor;
}

CollisionShape read_shape(const xml::Document& document, pugi::xml_node node) {
  Attributes attributes{document, node};
  CollisionShape shape{
      .kind = ShapeKind::box,
      .position = attributes.vec3("position").value_or(Vec3{}),
      .rotation = attributes.rotation("rpy"),
      .size = {},
  };
  const std::string_view name = node.name();
  if (name == "box") {
    shape.size = attributes.required_vec3("size");
  } else if (name == "cylinder") {
    shape.kind = ShapeKind::cylinder;
    shape.size = {attributes.required_number("diameter"), 0.0, attributes.required_number("height")};
  } else {
    document.fail(node, "a collision shape must be a <box> or a <cylinder>");
  }
  attributes.finish();
  return shape;
}

// Reads a .glb named by a vehicle file. Throws std::runtime_error if it can't.
std::vector<std::byte> read_asset_file(const std::filesystem::path& path) {
  const std::string contents = read_file(path);
  const auto bytes = std::as_bytes(std::span{contents});
  return {bytes.begin(), bytes.end()};
}

void read_visual(Attributes attributes, const std::filesystem::path* directory, Vehicle& vehicle) {
  const std::string_view asset = attributes.required_text("asset");
  runtime::Visual visual;
  visual.scale = attributes.vec3("scale").value_or(Vec3{1.0, 1.0, 1.0});
  if (const auto tint = attributes.vec3("tint")) {
    visual.tint = {static_cast<float>(tint->x), static_cast<float>(tint->y), static_cast<float>(tint->z)};
  }
  attributes.finish();
  if (!(visual.scale.x > 0.0 && visual.scale.y > 0.0 && visual.scale.z > 0.0)) {
    attributes.fail("scale must be positive");
  }
  if (const auto id = assets::parse_asset_id(asset)) {
    visual.asset = *id;
  } else if (directory == nullptr) {
    attributes.fail(std::format("asset must be an asset's name, \"sha256:\" and 64 hexadecimal digits, not '{}'; "
                                "a file can only be named from a vehicle file on disk",
                                asset));
  } else {
    std::vector<std::byte> contents = read_asset_file(*directory / asset);
    if (contents.size() > max_asset_file_size) {
      attributes.fail(std::format("{} is larger than 64 MiB", asset));
    }
    visual.asset = assets::sha256(contents);
    vehicle.assets.try_emplace(visual.asset, std::move(contents));
  }
  vehicle.visual = visual;
}

SensorSpec read_sensor(Attributes attributes, const std::vector<SensorSpec>& others) {
  const std::string type{attributes.required_text("type")};
  SensorSpec sensor{.name = std::string{attributes.text("name").value_or(type)},
                    .rate = attributes.number("rate").value_or(0.0),
                    .latency = attributes.number("latency").value_or(0.0),
                    .position = attributes.vec3("position").value_or(Vec3{}),
                    .attitude = attributes.rotation("rpy"),
                    .settings = ImuParams{}};
  if (std::ranges::contains(others, sensor.name, &SensorSpec::name)) {
    attributes.fail(std::format("there are two sensors named '{}'; name them apart", sensor.name));
  }
  if (type == "imu") {
    sensor.settings = ImuParams{
        .accel_noise_density = attributes.number("accel_noise_density").value_or(0.0),
        .accel_bias_random_walk = attributes.number("accel_bias_random_walk").value_or(0.0),
        .gyro_noise_density = attributes.number("gyro_noise_density").value_or(0.0),
        .gyro_bias_random_walk = attributes.number("gyro_bias_random_walk").value_or(0.0),
    };
  } else if (type == "barometer") {
    sensor.settings = BarometerParams{
        .noise_stddev = attributes.number("noise_stddev").value_or(0.0),
        .drift_random_walk = attributes.number("drift_random_walk").value_or(0.0),
        .ground_altitude = attributes.number("ground_altitude").value_or(0.0),
    };
  } else {
    attributes.fail(std::format("there is no sensor type '{}'; there are imu and barometer", type));
  }
  attributes.finish();
  return sensor;
}

}  // namespace

namespace detail {

Vehicle read_vehicle(const xml::Document& document, pugi::xml_node node, const std::filesystem::path* directory) {
  Vehicle vehicle;
  MultirotorModel& model = vehicle.model;
  int visuals = 0;
  int bodies = 0;
  int propulsions = 0;
  int collisions = 0;
  for (const pugi::xml_node child : document.children(node)) {
    const std::string_view name = child.name();
    if (name == "body") {
      ++bodies;
      read_body({document, child}, model.body);
    } else if (name == "propulsion") {
      ++propulsions;
      read_propulsion({document, child}, model.propulsion);
    } else if (name == "rotor") {
      model.rotors.push_back(read_rotor({document, child}));
    } else if (name == "collision") {
      ++collisions;
      Attributes{document, child}.finish();
      for (const pugi::xml_node shape : document.children(child)) {
        model.collision.push_back(read_shape(document, shape));
      }
    } else if (name == "visual") {
      if (++visuals > 1) {
        document.fail(child, "a vehicle has at most one <visual>");
      }
      read_visual({document, child}, directory, vehicle);
    } else if (name == "sensor") {
      model.sensors.push_back(read_sensor({document, child}, model.sensors));
    } else {
      document.fail(child, std::format("a <{}> has no <{}>", node.name(), name));
    }
  }

  const auto exactly_one = [&](int count, std::string_view what) {
    if (count != 1) {
      document.fail(node, std::format("needs exactly one {}, not {}", what, count));
    }
  };
  exactly_one(bodies, "<body>");
  exactly_one(propulsions, "<propulsion>");
  exactly_one(collisions, "<collision>");
  try {
    validate(model);
  } catch (const std::invalid_argument& error) {
    document.fail(node, error.what());
  }
  return vehicle;
}

}  // namespace detail

Vehicle parse_vehicle(std::string_view text) {
  const xml::Document document{text, "vehicle"};
  Attributes{document, document.root()}.finish();
  return detail::read_vehicle(document, document.root(), nullptr);
}

std::string read_file(const std::filesystem::path& path) {
  std::ifstream file{path, std::ios::binary};
  if (!file) {
    throw std::runtime_error{std::format("could not open {}", path.native())};
  }
  std::ostringstream contents;
  contents << file.rdbuf();
  if (file.bad()) {
    throw std::runtime_error{std::format("could not read {}", path.native())};
  }
  return std::move(contents).str();
}

Vehicle load_vehicle(const std::filesystem::path& path) {
  const std::string text = read_file(path);
  try {
    const xml::Document document{text, "vehicle"};
    Attributes{document, document.root()}.finish();
    const std::filesystem::path directory = path.parent_path();
    return detail::read_vehicle(document, document.root(), &directory);
  } catch (const std::invalid_argument& error) {
    throw std::invalid_argument{std::format("{}: {}", path.native(), error.what())};
  }
}

std::string write_vehicle(const MultirotorModel& model, const std::optional<runtime::Visual>& visual,
                          std::string_view asset_file) {
  std::string out;
  auto line = std::back_inserter(out);
  std::format_to(line, "<vehicle xmlns=\"{}\">\n", xml::core_namespace);

  const BodyParams& body = model.body;
  std::format_to(line, "  <body mass=\"{}\" inertia=\"{}\" linear_drag=\"{}\" angular_drag=\"{}\"/>\n",
                 format_number(body.mass), format_vec3(body.inertia), format_number(body.linear_drag),
                 format_number(body.angular_drag));

  const PropulsionParams& propulsion = model.propulsion;
  std::format_to(line,
                 "  <propulsion thrust_coefficient=\"{}\" torque_coefficient=\"{}\" max_rotor_speed=\"{}\"\n"
                 "              motor_time_constant=\"{}\" propeller_radius=\"{}\"/>\n",
                 format_number(propulsion.thrust_coefficient), format_number(propulsion.torque_coefficient),
                 format_number(propulsion.max_rotor_speed), format_number(propulsion.motor_time_constant),
                 format_number(propulsion.propeller_radius));

  for (const Rotor& rotor : model.rotors) {
    std::format_to(line, "  <rotor position=\"{}\" spin=\"{}\"/>\n", format_vec3(rotor.position),
                   rotor.spin > 0.0 ? "cw" : "ccw");
  }

  out += "  <collision>\n";
  for (const CollisionShape& shape : model.collision) {
    const Euler angles = to_euler(shape.rotation);
    const Vec3 rpy{angles.roll, angles.pitch, angles.yaw};
    const std::string placement =
        rpy.x == 0.0 && rpy.y == 0.0 && rpy.z == 0.0
            ? std::format("position=\"{}\"", format_vec3(shape.position))
            : std::format("position=\"{}\" rpy=\"{}\"", format_vec3(shape.position), format_vec3(rpy));
    switch (shape.kind) {
      case ShapeKind::box:
        std::format_to(line, "    <box {} size=\"{}\"/>\n", placement, format_vec3(shape.size));
        break;
      case ShapeKind::cylinder:
        std::format_to(line, "    <cylinder {} diameter=\"{}\" height=\"{}\"/>\n", placement,
                       format_number(shape.size.x), format_number(shape.size.z));
        break;
    }
  }
  out += "  </collision>\n";

  if (visual) {
    std::format_to(line, "  <visual asset=\"{}\"", asset_file.empty() ? assets::to_string(visual->asset) : asset_file);
    if (visual->scale.x != 1.0 || visual->scale.y != 1.0 || visual->scale.z != 1.0) {
      std::format_to(line, " scale=\"{}\"", format_vec3(visual->scale));
    }
    if (visual->tint != std::array{1.0f, 1.0f, 1.0f}) {
      std::format_to(line, " tint=\"{}\"", format_vec3({visual->tint[0], visual->tint[1], visual->tint[2]}));
    }
    out += "/>\n";
  }

  for (const SensorSpec& sensor : model.sensors) {
    std::format_to(line, "  <sensor type=\"{}\" name=\"{}\"", sensor_type(sensor), sensor.name);
    if (sensor.rate != 0.0) {
      std::format_to(line, " rate=\"{}\"", format_number(sensor.rate));
    }
    if (sensor.latency != 0.0) {
      std::format_to(line, " latency=\"{}\"", format_number(sensor.latency));
    }
    if (sensor.position.x != 0.0 || sensor.position.y != 0.0 || sensor.position.z != 0.0) {
      std::format_to(line, " position=\"{}\"", format_vec3(sensor.position));
    }
    if (const Euler angles = to_euler(sensor.attitude); angles.roll != 0.0 || angles.pitch != 0.0 || angles.yaw != 0.0) {
      std::format_to(line, " rpy=\"{}\"", format_vec3({angles.roll, angles.pitch, angles.yaw}));
    }
    if (const auto* imu = std::get_if<ImuParams>(&sensor.settings)) {
      std::format_to(line,
                     "\n          accel_noise_density=\"{}\" accel_bias_random_walk=\"{}\"\n"
                     "          gyro_noise_density=\"{}\" gyro_bias_random_walk=\"{}\"/>\n",
                     format_number(imu->accel_noise_density), format_number(imu->accel_bias_random_walk),
                     format_number(imu->gyro_noise_density), format_number(imu->gyro_bias_random_walk));
    } else if (const auto* barometer = std::get_if<BarometerParams>(&sensor.settings)) {
      std::format_to(line, "\n          noise_stddev=\"{}\" drift_random_walk=\"{}\" ground_altitude=\"{}\"/>\n",
                     format_number(barometer->noise_stddev), format_number(barometer->drift_random_walk),
                     format_number(barometer->ground_altitude));
    }
  }
  out += "</vehicle>\n";
  return out;
}

}  // namespace sim::files
