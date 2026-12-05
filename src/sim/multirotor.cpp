#include "sim/multirotor.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <stdexcept>
#include <string_view>
#include <variant>

namespace sim {
namespace {

bool positive(double value) { return std::isfinite(value) && value > 0.0; }
bool non_negative(double value) { return std::isfinite(value) && value >= 0.0; }

void require(bool condition, const char* what) {
  if (!condition) {
    throw std::invalid_argument{what};
  }
}

// As vehicle names, since the SITL protocol sends it in the same space.
bool valid_sensor_name(std::string_view name) {
  return !name.empty() && name.size() <= 32 && name.front() != '.' &&
         std::ranges::all_of(name, [](char c) {
           return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' ||
                  c == '_' || c == '.';
         });
}

}  // namespace

std::vector<SensorSpec> default_sensors() {
  return {
      {.name = "imu", .settings = ImuParams{}},
      {.name = "barometer", .rate = 50.0, .settings = BarometerParams{}},
  };
}

void validate(const MultirotorModel& model) {
  const BodyParams& body = model.body;
  require(positive(body.mass) && positive(body.inertia.x) && positive(body.inertia.y) && positive(body.inertia.z),
          "a vehicle's mass and inertia must be positive");
  require(non_negative(body.linear_drag) && non_negative(body.angular_drag), "drag can't be negative");

  const PropulsionParams& propulsion = model.propulsion;
  require(positive(propulsion.thrust_coefficient) && non_negative(propulsion.torque_coefficient) &&
              positive(propulsion.max_rotor_speed) && positive(propulsion.motor_time_constant) &&
              positive(propulsion.propeller_radius),
          "the thrust coefficient, rotor speed, motor time constant and propeller radius must be positive, and "
          "the torque coefficient not negative");

  if (model.rotors.empty() || model.rotors.size() > max_rotors) {
    throw std::invalid_argument{std::format("a vehicle needs 1 to {} rotors, not {}", max_rotors, model.rotors.size())};
  }
  for (const Rotor& rotor : model.rotors) {
    require(is_finite(rotor.position) && (rotor.spin == 1.0 || rotor.spin == -1.0),
            "a rotor needs a finite position and a spin of +1 or -1");
  }

  require(!model.collision.empty(), "a vehicle needs a collision shape");
  for (const CollisionShape& shape : model.collision) {
    const bool sized = positive(shape.size.x) && positive(shape.size.z) &&
                       (shape.kind == ShapeKind::cylinder || positive(shape.size.y));
    require(sized && is_finite(shape.position) && is_finite(shape.rotation),
            "a collision shape needs a finite position and rotation, and a positive size");
  }

  if (model.sensors.size() > max_sensors) {
    throw std::invalid_argument{std::format("a vehicle has at most {} sensors", max_sensors)};
  }
  for (std::size_t i = 0; i < model.sensors.size(); ++i) {
    const SensorSpec& sensor = model.sensors[i];
    require(valid_sensor_name(sensor.name), "a sensor needs a name of up to 32 letters, digits, '-', '_' and '.'");
    for (std::size_t j = 0; j < i; ++j) {
      if (model.sensors[j].name == sensor.name) {
        throw std::invalid_argument{std::format("there are two sensors named '{}'", sensor.name)};
      }
    }
    require(non_negative(sensor.rate) && non_negative(sensor.latency), "a sensor's rate and latency can't be negative");
    require(is_finite(sensor.position) && is_finite(sensor.attitude), "a sensor's mounting must be finite");
    if (const auto* imu = std::get_if<ImuParams>(&sensor.settings)) {
      require(non_negative(imu->accel_noise_density) && non_negative(imu->accel_bias_random_walk) &&
                  non_negative(imu->gyro_noise_density) && non_negative(imu->gyro_bias_random_walk),
              "sensor noise can't be negative");
    } else if (const auto* barometer = std::get_if<BarometerParams>(&sensor.settings)) {
      require(non_negative(barometer->noise_stddev) && non_negative(barometer->drift_random_walk) &&
                  std::isfinite(barometer->ground_altitude),
              "sensor noise can't be negative, and the ground altitude must be finite");
    }
  }
}

MultirotorModel make_multirotor(const SymmetricFrame& frame) {
  const int count = frame.rotor_count;
  if (count < 4 || count > static_cast<int>(max_rotors) || count % 2 != 0) {
    throw std::invalid_argument{
        std::format("rotor count must be even and between 4 and {}, got {}", max_rotors, count)};
  }
  if (!positive(frame.arm_length)) {
    throw std::invalid_argument{"the arm length must be positive"};
  }

  const FrameGeometry& geometry = frame.geometry;
  MultirotorModel model{
      .body = frame.body,
      .propulsion = frame.propulsion,
      .sensors = frame.sensors,
      .geometry = geometry,
      .rotors = {},
      .collision = {{.kind = ShapeKind::box, .size = 2.0 * geometry.hub_half_extents}},
  };
  constexpr double disc_thickness = 0.004;  // m
  for (int i = 0; i < count; ++i) {
    // Measured from the nose, clockwise seen from above (from +x towards +y).
    const double angle = 2.0 * std::numbers::pi * (i + 0.5) / count;
    const Vec3 position{frame.arm_length * std::cos(angle), frame.arm_length * std::sin(angle), -frame.rotor_height};
    model.rotors.push_back({.position = position, .spin = i % 2 == 0 ? -1.0 : 1.0});

    // An arm from the center out to the rotor, and the propeller's disc above it.
    const double arm_width = 2.0 * geometry.arm_half_width;
    model.collision.push_back({
        .kind = ShapeKind::box,
        .position = 0.5 * position,
        .rotation = from_euler({.yaw = angle}),
        .size = {std::hypot(position.x, position.y), arm_width, arm_width},
    });
    model.collision.push_back({
        .kind = ShapeKind::cylinder,
        .position = position + Vec3{0.0, 0.0, -geometry.propeller_height},
        .size = {2.0 * frame.propulsion.propeller_radius, 0.0, disc_thickness},
    });
  }
  validate(model);
  return model;
}

}  // namespace sim
