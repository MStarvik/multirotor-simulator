#pragma once

// Sensors as vehicle files describe them, and the measurements they deliver.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "sim/math.hpp"

namespace sim {

// Noise is given as continuous-time densities, as in datasheets and the usual
// (Kalibr, rotors_simulator) IMU noise model, and discretized for the sample
// interval. The defaults are those used for the ADIS16448 in rotors_simulator and
// PX4's Gazebo models.
struct ImuParams {
  double accel_noise_density = 0.00186;      // m/s²/√Hz
  double accel_bias_random_walk = 0.006;     // m/s³/√Hz
  double gyro_noise_density = 0.00018665;    // rad/s/√Hz
  double gyro_bias_random_walk = 3.8785e-5;  // rad/s²/√Hz
};

struct BarometerParams {
  double noise_stddev = 1.5;        // Pa, white noise per sample.
  double drift_random_walk = 0.2;   // Pa/√s, slowly wandering offset.
  double ground_altitude = 0.0;     // m above sea level at z = 0.
};

using SensorSettings = std::variant<ImuParams, BarometerParams>;

// A sensor on a vehicle, as its vehicle file describes it.
struct SensorSpec {
  std::string name;      // Unique on its vehicle.
  double rate = 0.0;     // Samples per second; 0 samples every step.
  double latency = 0.0;  // s from sampling to delivery.
  Vec3 position{};       // Where it is mounted, body frame, m.
  Quat attitude{};       // How: rotates the sensor's frame into the body frame.
  SensorSettings settings;
};

// The sensor's type, as vehicle files name it, and the format of its
// measurements, as the SITL protocol names it.
[[nodiscard]] std::string_view sensor_type(const SensorSpec& sensor);
[[nodiscard]] std::string_view sensor_format(const SensorSpec& sensor);

// The built-in formats, laid out as their structs in multirotor_sim/sitl.h.
struct ImuMeasurement {          // "imu/1"
  double specific_force[3];      // Sensor frame, m/s². Reads (0, 0, -g) when level and at rest.
  double angular_velocity[3];    // Sensor frame, rad/s.
};
struct BarometerMeasurement {    // "barometer/1"
  double pressure;               // Pa
  double temperature;            // °C
};

// A measurement as delivered: which of the vehicle's sensors took it, when, and its
// bytes in the sensor's format.
struct Measurement {
  std::size_t sensor = 0;
  std::uint64_t sample_step = 0;
  std::vector<std::byte> data;

  template <typename T>
  [[nodiscard]] T as() const {
    T value{};
    std::memcpy(&value, data.data(), std::min(sizeof value, data.size()));
    return value;
  }
};

}  // namespace sim
