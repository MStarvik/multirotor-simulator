#include "mcp/tools.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <span>
#include <utility>

#include <multirotor_sim/sim.h>

#include "files/vehicle_file.hpp"
#include "ipc/messages.hpp"
#include "runtime/sim_runner.hpp"
#include "sim/math.hpp"
#include "sim/multirotor.hpp"

namespace sim::mcp {
namespace {

// -----------------------------------------------------------------------------
// Arguments
// -----------------------------------------------------------------------------

enum class Type { string, number, integer };

struct Parameter {
  std::string_view name;
  Type type;
  std::string_view description;  // Empty for none.
  bool required = false;
};

constexpr Parameter instance_parameter{"instance", Type::string, "Simulator, not vehicle; omit if only one runs"};

Json make_schema(std::span<const Parameter> parameters) {
  Json::Object properties;
  Json::Array required;
  for (const Parameter& parameter : parameters) {
    // Built with emplace_back rather than from an initializer list, which GCC 16
    // wrongly warns about (-Warray-bounds) at -O3.
    Json::Object property;
    property.emplace_back("type", parameter.type == Type::string   ? "string"
                                  : parameter.type == Type::number ? "number"
                                                                   : "integer");
    if (!parameter.description.empty()) {
      property.emplace_back("description", parameter.description);
    }
    properties.emplace_back(std::string{parameter.name}, std::move(property));
    if (parameter.required) {
      required.emplace_back(parameter.name);
    }
  }
  Json::Object schema{{"type", "object"}, {"properties", std::move(properties)}};
  if (!required.empty()) {
    schema.emplace_back("required", std::move(required));
  }
  schema.emplace_back("additionalProperties", false);
  return schema;
}

std::string join(const std::vector<std::string>& names) {
  std::string joined;
  for (const std::string& name : names) {
    joined += joined.empty() ? name : ", " + name;
  }
  return joined;
}

// The first of prefix<first>, prefix<first + 1>, ... that isn't taken, for
// something the model didn't name.
std::string unused_name(std::string_view prefix, const std::vector<std::string>& taken, std::size_t first = 1) {
  for (std::size_t n = first;; ++n) {
    std::string name = std::format("{}{}", prefix, n);
    if (!std::ranges::contains(taken, name)) {
      return name;
    }
  }
}

// Names in prose are quoted, so that a vehicle named 0 doesn't read as a count.
std::string in_quotes(std::string_view name) { return std::format("\"{}\"", name); }

std::string join_quoted(const std::vector<std::string>& names) {
  std::string joined;
  for (const std::string& name : names) {
    joined += (joined.empty() ? "" : ", ") + in_quotes(name);
  }
  return joined;
}

// A tool's arguments, checked against its parameters. Forgiving where a small model
// is likely to slip but the meaning is clear: null for a missing argument, numbers
// as strings, and names as numbers.
class Arguments {
 public:
  Arguments(const Json& arguments, std::span<const Parameter> parameters) : parameters_{parameters} {
    if (arguments.is_null()) {
      return;
    }
    if (!arguments.is_object()) {
      throw ToolError{"The arguments must be an object."};
    }
    for (const auto& [name, value] : arguments.as_object()) {
      if (std::ranges::find(parameters, name, &Parameter::name) == parameters.end()) {
        std::vector<std::string> names;
        for (const Parameter& parameter : parameters) {
          names.emplace_back(parameter.name);
        }
        throw ToolError{names.empty() ? std::format("Unknown argument {}. This tool takes no arguments.", name)
                                      : std::format("Unknown argument {}. Arguments: {}.", name, join(names))};
      }
      if (!value.is_null()) {
        values_.emplace_back(name, value);
      }
    }
    for (const Parameter& parameter : parameters) {
      if (parameter.required && find(parameter.name) == nullptr) {
        throw ToolError{std::format("Missing argument {}.", parameter.name)};
      }
    }
  }

  [[nodiscard]] std::optional<std::string> string(std::string_view name) const {
    const Json* value = find(name);
    if (value == nullptr) {
      return std::nullopt;
    }
    if (value->is_string()) {
      return value->as_string();
    }
    if (value->is_number() && value->as_number() == std::trunc(value->as_number())) {
      return std::format("{}", static_cast<long long>(value->as_number()));  // A vehicle named 0.
    }
    throw ToolError{std::format("{} must be a string.", name)};
  }

  [[nodiscard]] std::optional<double> number(std::string_view name) const {
    const Json* value = find(name);
    if (value == nullptr) {
      return std::nullopt;
    }
    double number = 0.0;
    if (value->is_number()) {
      number = value->as_number();
    } else if (value->is_string()) {
      const std::string& text = value->as_string();
      const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), number);
      if (error != std::errc{} || end != text.data() + text.size()) {
        throw ToolError{std::format("{} must be a number.", name)};
      }
    } else {
      throw ToolError{std::format("{} must be a number.", name)};
    }
    if (!std::isfinite(number)) {
      throw ToolError{std::format("{} must be a finite number.", name)};
    }
    const auto parameter = std::ranges::find(parameters_, name, &Parameter::name);
    if (parameter != parameters_.end() && parameter->type == Type::integer && number != std::trunc(number)) {
      throw ToolError{std::format("{} must be a whole number.", name)};
    }
    return number;
  }

  // For a required argument, which the constructor checked is there.
  [[nodiscard]] std::string required_string(std::string_view name) const { return *string(name); }

  [[nodiscard]] std::optional<double> optional_positive(std::string_view name) const {
    const std::optional<double> value = number(name);
    if (value && *value <= 0.0) {
      throw ToolError{std::format("{} must be more than 0.", name)};
    }
    return value;
  }

  [[nodiscard]] std::optional<double> altitude() const {
    const std::optional<double> value = number("altitude");
    if (value && *value < 0.0) {
      throw ToolError{"altitude must be 0 or more."};
    }
    return value;
  }

  // A vehicle's or obstacle's name if given, checked as the simulator would.
  [[nodiscard]] std::optional<std::string> name() const {
    std::optional<std::string> value = string("name");
    if (value && !runtime::is_valid_name(*value)) {
      throw ToolError{std::format("Invalid name {}. Use up to {} letters, digits, -, _ and ., not starting with .",
                                  in_quotes(*value), runtime::max_name_length)};
    }
    return value;
  }

 private:
  [[nodiscard]] const Json* find(std::string_view name) const {
    const auto value = std::ranges::find(values_, name, &std::pair<std::string, Json>::first);
    return value != values_.end() ? &value->second : nullptr;
  }

  std::span<const Parameter> parameters_;
  std::vector<std::pair<std::string, Json>> values_;
};

// -----------------------------------------------------------------------------
// Units and colors
// -----------------------------------------------------------------------------

// Divides by the steps per unit rather than multiplying by the step, so that the
// result is the double nearest the rounded value, which prints short: 330 / 100 is
// 3.3, where 330 * 0.01 is 3.3000000000000003.
double round_to(double value, double step) {
  const double steps_per_unit = 1.0 / step;
  const double rounded = std::round(value * steps_per_unit) / steps_per_unit;
  return rounded == 0.0 ? 0.0 : rounded;  // Not -0.
}

double meters(double value) { return round_to(value, 0.01); }

double to_radians(double degrees) { return degrees * std::numbers::pi / 180.0; }

// Whole degrees in [0, 360).
double to_heading(double radians) {
  const double degrees = std::round(radians * 180.0 / std::numbers::pi);
  const double heading = std::fmod(std::fmod(degrees, 360.0) + 360.0, 360.0);
  return heading == 0.0 ? 0.0 : heading;
}

struct NamedColor {
  std::string_view name;
  std::array<std::uint8_t, 3> srgb;
};

// Chosen to read well in the viewer. Gray is the simulator's default obstacle color.
constexpr std::array named_colors{
    NamedColor{"red", {210, 60, 60}},     NamedColor{"orange", {240, 140, 40}},
    NamedColor{"yellow", {240, 210, 60}}, NamedColor{"green", {60, 180, 75}},
    NamedColor{"blue", {60, 120, 210}},   NamedColor{"purple", {140, 80, 200}},
    NamedColor{"brown", {140, 90, 50}},   NamedColor{"white", {240, 240, 240}},
    NamedColor{"gray", {196, 196, 200}},  NamedColor{"black", {40, 40, 40}},
};
constexpr std::string_view default_color = "gray";

float to_linear(std::uint8_t srgb) {
  const double c = srgb / 255.0;
  return static_cast<float>(c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4));
}

std::uint8_t to_srgb(float linear) {
  const double c = std::clamp(static_cast<double>(linear), 0.0, 1.0);
  const double srgb = c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
  return static_cast<std::uint8_t>(std::lround(srgb * 255.0));
}

std::string lowercase(std::string_view text) {
  std::string lower{text};
  for (char& c : lower) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return lower;
}

// A color name or #rrggbb, as linear RGB.
std::array<float, 3> parse_color(std::string_view text) {
  std::string color = lowercase(text);
  if (color == "grey") {
    color = "gray";
  }
  for (const NamedColor& named : named_colors) {
    if (named.name == color) {
      return {to_linear(named.srgb[0]), to_linear(named.srgb[1]), to_linear(named.srgb[2])};
    }
  }
  std::string_view hex = color;
  if (hex.starts_with('#')) {
    hex.remove_prefix(1);
  }
  std::array<float, 3> linear{};
  bool valid = hex.size() == 6;
  for (std::size_t i = 0; valid && i < 3; ++i) {
    std::uint8_t channel = 0;
    const char* first = hex.data() + 2 * i;
    const auto [end, error] = std::from_chars(first, first + 2, channel, 16);
    valid = error == std::errc{} && end == first + 2;
    linear[i] = to_linear(channel);
  }
  if (!valid) {
    std::vector<std::string> names;
    for (const NamedColor& named : named_colors) {
      names.emplace_back(named.name);
    }
    throw ToolError{std::format("Unknown color {}. Use #rrggbb or one of: {}.", text, join(names))};
  }
  return linear;
}

// The color's name if it has one, or else #rrggbb.
std::string color_name(const std::array<float, 3>& linear) {
  const std::array srgb{to_srgb(linear[0]), to_srgb(linear[1]), to_srgb(linear[2])};
  for (const NamedColor& named : named_colors) {
    if (named.srgb == srgb) {
      return std::string{named.name};
    }
  }
  return std::format("#{:02x}{:02x}{:02x}", srgb[0], srgb[1], srgb[2]);
}

// -----------------------------------------------------------------------------
// The scene
// -----------------------------------------------------------------------------

// Vehicles holding the simulation, because they have no flight controller or it
// hasn't answered.
std::vector<std::string> waiting_for(const ipc::Scene& scene) {
  std::vector<std::string> names;
  for (const ipc::SceneVehicle& vehicle : scene.vehicles) {
    if (!vehicle.controller_connected || vehicle.waiting_for_controller) {
      names.push_back(vehicle.name);
    }
  }
  return names;
}

// Empty if nothing holds the simulation.
std::string waiting_note(const ipc::Scene& scene) {
  const std::vector<std::string> names = waiting_for(scene);
  return names.empty() ? std::string{}
                       : std::format("\nThe simulation waits until these vehicles have a flight controller: {}.",
                                     join_quoted(names));
}

// A vehicle without a flight controller also says where one connects.
Json describe_vehicle(const ipc::SceneVehicle& vehicle, const std::filesystem::path& socket) {
  Json::Object description{
      {"name", vehicle.name},
      {"north", meters(vehicle.position.x)},
      {"east", meters(vehicle.position.y)},
      {"altitude", meters(-vehicle.position.z)},
      {"heading", to_heading(to_euler(vehicle.attitude).yaw)},
      {"rotors", vehicle.rotor_count},
      {"controller", vehicle.controller_connected},
  };
  if (!vehicle.controller_connected) {
    description.emplace_back("sitl_socket", socket.native());
  }
  return description;
}

Json describe_obstacle(const runtime::Obstacle& obstacle) {
  Json::Object description{
      {"name", obstacle.name},
      {"shape", obstacle.shape == runtime::ObstacleShape::cylinder ? "cylinder" : "box"},
      {"north", meters(obstacle.position.x)},
      {"east", meters(obstacle.position.y)},
      {"altitude", meters(-obstacle.position.z)},
  };
  if (obstacle.shape == runtime::ObstacleShape::cylinder) {
    description.emplace_back("diameter", meters(obstacle.size.x));
    description.emplace_back("height", meters(obstacle.size.z));
  } else {
    description.emplace_back("length", meters(obstacle.size.x));
    description.emplace_back("width", meters(obstacle.size.y));
    description.emplace_back("height", meters(obstacle.size.z));
    description.emplace_back("heading", to_heading(obstacle.yaw));
  }
  description.emplace_back("color", color_name(obstacle.color));
  if (obstacle.mass > 0.0) {
    // Where it was placed, not where it has been pushed to.
    description.emplace_back("mass", round_to(obstacle.mass, 0.001));
  }
  return description;
}

std::string state_of(const ipc::Scene& scene) {
  if (scene.paused) {
    return "paused";
  }
  return waiting_for(scene).empty() ? "playing" : "waiting";
}

Json describe_scene(const Simulators& simulators, const std::string& instance, const ipc::Scene& scene) {
  Json::Object description{
      {"instance", instance},
      {"time", round_to(scene.time, 0.01)},
      {"state", state_of(scene)},
  };
  if (const std::vector<std::string> names = waiting_for(scene); !names.empty()) {
    Json::Array waiting;
    for (const std::string& name : names) {
      waiting.emplace_back(name);
    }
    description.emplace_back("waiting_for", std::move(waiting));
  }
  Json::Array vehicles;
  for (const ipc::SceneVehicle& vehicle : scene.vehicles) {
    vehicles.push_back(describe_vehicle(vehicle, simulators.vehicle_socket(instance, vehicle.name)));
  }
  Json::Array obstacles;
  for (const runtime::Obstacle& obstacle : scene.obstacles) {
    obstacles.push_back(describe_obstacle(obstacle));
  }
  description.emplace_back("vehicles", std::move(vehicles));
  description.emplace_back("obstacles", std::move(obstacles));
  return description;
}

std::string vehicle_names(const ipc::Scene& scene) {
  std::vector<std::string> names;
  for (const ipc::SceneVehicle& vehicle : scene.vehicles) {
    names.push_back(vehicle.name);
  }
  return names.empty() ? "There are no vehicles." : std::format("Vehicles: {}.", join_quoted(names));
}

std::string obstacle_names(const ipc::Scene& scene) {
  std::vector<std::string> names;
  for (const runtime::Obstacle& obstacle : scene.obstacles) {
    names.push_back(obstacle.name);
  }
  return names.empty() ? "There are no obstacles." : std::format("Obstacles: {}.", join_quoted(names));
}

// -----------------------------------------------------------------------------
// Requests
// -----------------------------------------------------------------------------

// Sends a request; throws ToolError with the simulator's reason if it is refused.
void request(Simulator& simulator, std::span<const std::byte> message) {
  const sim_ctl_reply reply = simulator.request(message);
  if (reply.status != SIM_OK) {
    std::string reason{reply.message};
    if (!reason.empty()) {
      reason.front() = static_cast<char>(std::toupper(static_cast<unsigned char>(reason.front())));
    }
    throw ToolError{reason.empty() ? std::string{"The simulator refused."} : reason + "."};
  }
}

void set_paused(Simulator& simulator, bool paused) {
  request(simulator, ipc::to_bytes(sim_ctl_pause{
                         .header = ipc::make_header(SIM_CTL_PAUSE), .paused = paused ? 1u : 0u, .reserved = 0}));
}

// Throws ToolError if a vehicle or obstacle isn't there, listing those that are.
void remove(Simulator& simulator, bool vehicle, const std::string& name) {
  sim_ctl_remove_vehicle message{.header = ipc::make_header(vehicle ? SIM_CTL_REMOVE_VEHICLE : SIM_CTL_REMOVE_OBSTACLE),
                                 .name = {}};
  static_assert(sizeof(sim_ctl_remove_vehicle) == sizeof(sim_ctl_remove_obstacle));
  ipc::write_name(name, message.name);
  const sim_ctl_reply reply = simulator.request(ipc::to_bytes(message));
  if (reply.status == SIM_NOT_FOUND) {
    const ipc::Scene scene = simulator.scene();
    throw ToolError{vehicle ? std::format("No vehicle named {}. {}", in_quotes(name), vehicle_names(scene))
                            : std::format("No obstacle named {}. {}", in_quotes(name), obstacle_names(scene))};
  }
  if (reply.status != SIM_OK) {
    throw ToolError{std::format("The simulator refused: {}.", reply.message)};
  }
}

// An obstacle as set_box or set_cylinder give it. Changing an existing obstacle,
// which must be of the same shape, what is left out stays as it was. For a new
// one, the position and heading default to 0 and the color to gray, and the sizes
// are needed.
struct ObstacleArguments {
  std::optional<std::string> name;  // Made up for a new obstacle if not given.
  runtime::ObstacleShape shape;
  std::optional<double> north;
  std::optional<double> east;
  std::optional<double> altitude;
  std::optional<double> heading;  // Degrees.
  std::array<std::optional<double>, 3> size;  // As in runtime::Obstacle.
  std::array<std::string_view, 3> size_names;
  std::optional<std::array<float, 3>> color;
  std::optional<double> mass;  // kg

  ObstacleArguments(const Arguments& arguments, runtime::ObstacleShape obstacle_shape)
      : name{arguments.name()},
        shape{obstacle_shape},
        north{arguments.number("north")},
        east{arguments.number("east")},
        altitude{arguments.altitude()},
        heading{arguments.number("heading")},
        color{arguments.string("color").transform([](const std::string& c) { return parse_color(c); })},
        mass{arguments.number("mass")} {
    if (mass && *mass < 0.0) {
      throw ToolError{"mass can't be negative; 0 fixes it in place."};
    }
    if (shape == runtime::ObstacleShape::cylinder) {
      const std::optional<double> diameter = arguments.optional_positive("diameter");
      size = {diameter, diameter, arguments.optional_positive("height")};
      size_names = {"diameter", "diameter", "height"};
    } else {
      size = {arguments.optional_positive("length"), arguments.optional_positive("width"),
              arguments.optional_positive("height")};
      size_names = {"length", "width", "height"};
    }
  }
};

std::string_view shape_name(runtime::ObstacleShape shape) {
  return shape == runtime::ObstacleShape::cylinder ? "cylinder" : "box";
}

// Adds or changes an obstacle, and says what it is now.
std::string set_obstacle(Simulator& simulator, const ObstacleArguments& given) {
  const ipc::Scene before = simulator.scene();
  std::string name;
  if (given.name) {
    name = *given.name;
  } else {
    std::vector<std::string> taken;
    for (const runtime::Obstacle& obstacle : before.obstacles) {
      taken.push_back(obstacle.name);
    }
    name = unused_name(shape_name(given.shape), taken);
  }
  const auto existing = std::ranges::find(before.obstacles, name, &runtime::Obstacle::name);
  // The shapes' sizes don't carry over, so another shape's name is refused rather
  // than taken over.
  if (existing != before.obstacles.end() && existing->shape != given.shape) {
    throw ToolError{std::format("{} is a {}, which set_{} can't change. Use set_{}, another name, or "
                                "remove_obstacle first.",
                                in_quotes(name), shape_name(existing->shape), shape_name(given.shape),
                                shape_name(existing->shape))};
  }
  const bool change = existing != before.obstacles.end();
  runtime::Obstacle obstacle = change ? *existing
                                      : runtime::Obstacle{.name = name,
                                                          .shape = given.shape,
                                                          .position = {},
                                                          .size = {},
                                                          .yaw = 0.0,
                                                          .color = parse_color(default_color)};
  obstacle.position = {given.north.value_or(obstacle.position.x), given.east.value_or(obstacle.position.y),
                       given.altitude ? -*given.altitude : obstacle.position.z};
  obstacle.yaw = given.heading ? to_radians(*given.heading) : obstacle.yaw;
  obstacle.color = given.color.value_or(obstacle.color);
  obstacle.mass = given.mass.value_or(obstacle.mass);
  std::array<double*, 3> size{&obstacle.size.x, &obstacle.size.y, &obstacle.size.z};
  for (std::size_t i = 0; i < 3; ++i) {
    if (given.size[i]) {
      *size[i] = *given.size[i];
    } else if (!change) {
      throw ToolError{std::format("{} is needed for a new {}.", given.size_names[i], shape_name(given.shape))};
    }
  }
  request(simulator, ipc::to_bytes(sim_ctl_set_obstacle{.header = ipc::make_header(SIM_CTL_SET_OBSTACLE),
                                                         .obstacle = ipc::encode_obstacle(obstacle)}));
  return std::format("{} {}: {}", change ? "Changed" : "Added", shape_name(obstacle.shape),
                     describe_obstacle(obstacle).dump());
}

// -----------------------------------------------------------------------------
// The tools
// -----------------------------------------------------------------------------

constexpr std::array instance_only{instance_parameter};

constexpr std::array spawn_parameters{
    Parameter{"name", Type::string, "Unique; made up if left out"},
    Parameter{"north", Type::number, "m; default 0"},
    Parameter{"east", Type::number, "m; default 0"},
    Parameter{"altitude", Type::number, "m above ground; default 0"},
    Parameter{"heading", Type::number, "Degrees clockwise from north; default 0"},
    Parameter{"rotors", Type::integer, "4 quad, 6 hexa, 8 octo, up to 12; default from the simulator"},
    instance_parameter,
};

constexpr std::array name_parameters{
    Parameter{"name", Type::string, "", true},
    instance_parameter,
};

// Changing an obstacle, what is left out stays as it was: the tools' descriptions
// say so once rather than every parameter's.
constexpr Parameter color_parameter{"color", Type::string, "Name like red, or #rrggbb; default gray"};
constexpr Parameter base_altitude_parameter{"altitude", Type::number, "m, of its base; default 0"};
constexpr Parameter center_north_parameter{"north", Type::number, "m, of its center; default 0"};
constexpr Parameter center_east_parameter{"east", Type::number, "m, of its center; default 0"};
constexpr Parameter mass_parameter{"mass", Type::number,
                                   "kg; more than 0 makes it pushable: vehicles push it and it falls, and a reset "
                                   "puts it back. Default 0, fixed"};

constexpr std::array box_parameters{
    Parameter{"name", Type::string, "Like wall; made up if left out"},
    center_north_parameter,
    center_east_parameter,
    Parameter{"length", Type::number, "m, along its heading; needed for a new box"},
    Parameter{"width", Type::number, "m; needed for a new box"},
    Parameter{"height", Type::number, "m; needed for a new box"},
    Parameter{"heading", Type::number, "Degrees clockwise from north; default 0"},
    base_altitude_parameter,
    color_parameter,
    mass_parameter,
    instance_parameter,
};

constexpr std::array cylinder_parameters{
    Parameter{"name", Type::string, "Like pole; made up if left out"},
    center_north_parameter,
    center_east_parameter,
    Parameter{"diameter", Type::number, "m; needed for a new cylinder"},
    Parameter{"height", Type::number, "m; needed for a new cylinder"},
    base_altitude_parameter,
    color_parameter,
    mass_parameter,
    instance_parameter,
};

}  // namespace

std::vector<Tool> make_tools(const Simulators& simulators) {
  // Each tool checks its arguments before connecting, so that a mistake is reported
  // as such even when no simulator is running.
  const auto connect = [simulators](const Arguments& arguments) {
    return simulators.connect(arguments.string("instance"));
  };

  std::vector<Tool> tools;
  tools.push_back({
      .name = "list_instances",
      .description = "List running simulators.",
      .input_schema = make_schema({}),
      .call =
          [simulators](const Json& json) {
            const Arguments arguments{json, {}};
            Json::Array instances;
            for (const std::string& instance : simulators.running()) {
              try {
                Simulator simulator = simulators.connect(instance);
                const ipc::Scene scene = simulator.scene();
                instances.push_back(Json::Object{
                    {"instance", instance},
                    {"state", state_of(scene)},
                    {"time", round_to(scene.time, 0.01)},
                    {"vehicles", scene.vehicles.size()},
                    {"obstacles", scene.obstacles.size()},
                });
              } catch (const ToolError&) {
                // It stopped meanwhile.
              }
            }
            return instances.empty() ? std::string{"No simulator is running."} : Json{std::move(instances)}.dump();
          },
  });

  tools.push_back({
      .name = "status",
      .description = "Show a simulator's time, state, vehicles and obstacles. Use it to look up their names, "
                     "positions and SITL sockets.",
      .input_schema = make_schema(instance_only),
      .call =
          [connect, simulators](const Json& json) {
            const Arguments arguments{json, instance_only};
            Simulator simulator = connect(arguments);
            return describe_scene(simulators, simulator.instance(), simulator.scene()).dump();
          },
  });

  tools.push_back({
      .name = "play",
      .description = "Run the simulation.",
      .input_schema = make_schema(instance_only),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, instance_only};
            Simulator simulator = connect(arguments);
            set_paused(simulator, false);
            return "Playing." + waiting_note(simulator.scene());
          },
  });

  tools.push_back({
      .name = "pause",
      .description = "Pause the simulation.",
      .input_schema = make_schema(instance_only),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, instance_only};
            Simulator simulator = connect(arguments);
            set_paused(simulator, true);
            return std::format("Paused at {} s.", round_to(simulator.scene().time, 0.01));
          },
  });

  tools.push_back({
      .name = "reset",
      .description = "Move every vehicle and pushable obstacle back to its start and set time to 0. Vehicles and "
                     "obstacles are kept.",
      .input_schema = make_schema(instance_only),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, instance_only};
            Simulator simulator = connect(arguments);
            request(simulator, ipc::to_bytes(ipc::make_header(SIM_CTL_RESET)));
            return "Reset. Every vehicle and pushable obstacle is back at its start, and time is 0." +
                   waiting_note(simulator.scene());
          },
  });

  tools.push_back({
      .name = "spawn_vehicle",
      .description = "Add a vehicle and return its SITL socket. The simulation waits until a flight controller "
                     "connects to it.",
      .input_schema = make_schema(spawn_parameters),
      .call =
          [connect, simulators](const Json& json) {
            const Arguments arguments{json, spawn_parameters};
            const std::optional<std::string> given_name = arguments.name();
            const double north = arguments.number("north").value_or(0.0);
            const double east = arguments.number("east").value_or(0.0);
            const double altitude = arguments.altitude().value_or(0.0);
            const double heading = arguments.number("heading").value_or(0.0);
            const double rotors = arguments.number("rotors").value_or(0.0);
            if (rotors != 0.0 && (rotors < 4.0 || rotors > SIM_MAX_ROTORS || std::fmod(rotors, 2.0) != 0.0)) {
              throw ToolError{std::format("rotors must be even, from 4 to {}.", SIM_MAX_ROTORS)};
            }

            Simulator simulator = connect(arguments);
            std::string name;
            if (given_name) {
              name = *given_name;
            } else {
              std::vector<std::string> taken;
              for (const ipc::SceneVehicle& vehicle : simulator.scene().vehicles) {
                taken.push_back(vehicle.name);
              }
              name = unused_name("drone", taken, 0);  // As the simulator names its vehicles.
            }
            SymmetricFrame frame;
            if (rotors != 0.0) {
              frame.rotor_count = static_cast<int>(rotors);
            }
            const sim_ctl_reply reply = simulator.request(ipc::encode_spawn(
                0, {.name = name,
                    .position = {north, east, -altitude},
                    .yaw = to_radians(heading),
                    .vehicle = files::write_vehicle(make_multirotor(frame))}));
            if (reply.status == SIM_EXISTS) {
              throw ToolError{
                  std::format("A vehicle named {} exists already. {}", in_quotes(name),
                              vehicle_names(simulator.scene()))};
            }
            if (reply.status != SIM_OK) {
              throw ToolError{std::format("The simulator refused: {}.", reply.message)};
            }
            return std::format(
                "Spawned {} at north {}, east {}, altitude {}, heading {}.\n"
                "Its SITL socket is {}\n"
                "The simulation waits until a flight controller connects there.",
                in_quotes(name), meters(north), meters(east), meters(altitude), to_heading(to_radians(heading)),
                simulators.vehicle_socket(simulator.instance(), name).native());
          },
  });

  tools.push_back({
      .name = "remove_vehicle",
      .description = "Remove a vehicle.",
      .input_schema = make_schema(name_parameters),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, name_parameters};
            const std::string name = arguments.required_string("name");
            Simulator simulator = connect(arguments);
            remove(simulator, true, name);
            return std::format("Removed vehicle {}.", in_quotes(name));
          },
  });

  tools.push_back({
.name = "set_box",
      .description = "Add a box obstacle, or change the one with this name, keeping what is left out.",
      .input_schema = make_schema(box_parameters),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, box_parameters};
            const ObstacleArguments given{arguments, runtime::ObstacleShape::box};
            Simulator simulator = connect(arguments);
            return set_obstacle(simulator, given);
          },
  });

  tools.push_back({
      .name = "set_cylinder",
      .description = "Add an upright cylinder obstacle, or change the one with this name, keeping what is left out.",
      .input_schema = make_schema(cylinder_parameters),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, cylinder_parameters};
            const ObstacleArguments given{arguments, runtime::ObstacleShape::cylinder};
            Simulator simulator = connect(arguments);
            return set_obstacle(simulator, given);
          },
  });

  tools.push_back({
            .name = "remove_obstacle",
      .description = "Remove an obstacle. status lists them.",
      .input_schema = make_schema(name_parameters),
      .call =
          [connect](const Json& json) {
            const Arguments arguments{json, name_parameters};
            const std::string name = arguments.required_string("name");
            Simulator simulator = connect(arguments);
            remove(simulator, false, name);
            return std::format("Removed obstacle {}.", in_quotes(name));
          },
  });

  return tools;
}

}  // namespace sim::mcp
