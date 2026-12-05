#include "sim/sensors.hpp"

#include <cmath>
#include <random>
#include <span>
#include <utility>

namespace sim {
namespace {

// International Standard Atmosphere, troposphere.
constexpr double sea_level_pressure = 101325.0;    // Pa
constexpr double sea_level_temperature = 288.15;   // K
constexpr double temperature_lapse_rate = 0.0065;  // K/m
constexpr double pressure_exponent = 5.25588;      // g M / (R L)

// Spreads the bits of a seed, so that nearby seeds give unrelated generators.
std::uint64_t mix(std::uint64_t x) {
  x += 0x9e3779b97f4a7c15;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9;
  x = (x ^ (x >> 27)) * 0x94d049bb133111eb;
  return x ^ (x >> 31);
}

// FNV-1a: a name's own number, the same on every run and platform.
std::uint64_t hash(std::string_view name) {
  std::uint64_t h = 0xcbf29ce484222325;
  for (const char c : name) {
    h = (h ^ static_cast<unsigned char>(c)) * 0x100000001b3;
  }
  return h;
}

template <typename T>
void append(std::vector<std::byte>& out, const T& value) {
  const auto bytes = std::as_bytes(std::span{&value, 1});
  out.insert(out.end(), bytes.begin(), bytes.end());
}

void copy(const Vec3& from, double (&to)[3]) {
  to[0] = from.x;
  to[1] = from.y;
  to[2] = from.z;
}

class NoisySensor : public Sensor {
 public:
  void reset(std::uint64_t seed) override {
    rng_.seed(seed);
    standard_normal_.reset();
  }

 protected:
  double gaussian(double stddev) { return stddev * standard_normal_(rng_); }
  Vec3 gaussian_vec(double stddev) { return {gaussian(stddev), gaussian(stddev), gaussian(stddev)}; }

 private:
  std::mt19937_64 rng_;
  std::normal_distribution<double> standard_normal_;
};

class Imu final : public NoisySensor {
 public:
  Imu(const SensorSpec& spec, const ImuParams& params, double sample_interval)
      : mount_{spec.attitude}, params_{params}, dt_{sample_interval} {}

  void reset(std::uint64_t seed) override {
    NoisySensor::reset(seed);
    accel_bias_ = {};
    gyro_bias_ = {};
  }

  // Its mounting rotates what it measures. Where it is mounted doesn't yet add the
  // acceleration of turning about the center of mass.
  void sample(const VehicleState& truth, std::vector<std::byte>& out) override {
    // Discretization: a bias random walk grows by density·√dt per sample, while
    // white noise sampled at 1/dt has standard deviation density/√dt.
    accel_bias_ += gaussian_vec(params_.accel_bias_random_walk * std::sqrt(dt_));
    gyro_bias_ += gaussian_vec(params_.gyro_bias_random_walk * std::sqrt(dt_));

    // An accelerometer measures acceleration minus gravity.
    const Quat to_sensor = conjugate(truth.attitude * mount_);
    const Vec3 specific_force = rotate(to_sensor, truth.acceleration - Vec3{0.0, 0.0, gravity});
    const Vec3 angular_velocity = rotate(conjugate(mount_), truth.angular_velocity);
    ImuMeasurement measurement{};
    copy(specific_force + accel_bias_ + gaussian_vec(params_.accel_noise_density / std::sqrt(dt_)),
         measurement.specific_force);
    copy(angular_velocity + gyro_bias_ + gaussian_vec(params_.gyro_noise_density / std::sqrt(dt_)),
         measurement.angular_velocity);
    append(out, measurement);
  }

 private:
  Quat mount_;
  ImuParams params_;
  double dt_;
  Vec3 accel_bias_;
  Vec3 gyro_bias_;
};

class Barometer final : public NoisySensor {
 public:
  Barometer(const SensorSpec& spec, const BarometerParams& params, double sample_interval)
      : position_{spec.position}, params_{params}, dt_{sample_interval} {}

  void reset(std::uint64_t seed) override {
    NoisySensor::reset(seed);
    drift_ = 0.0;
  }

  void sample(const VehicleState& truth, std::vector<std::byte>& out) override {
    drift_ += gaussian(params_.drift_random_walk * std::sqrt(dt_));
    // At the height it is mounted at. Up is -z.
    const Vec3 position = truth.position + rotate(truth.attitude, position_);
    const double altitude = params_.ground_altitude - position.z;
    const double temperature = sea_level_temperature - temperature_lapse_rate * altitude;
    const double pressure = sea_level_pressure * std::pow(temperature / sea_level_temperature, pressure_exponent);
    append(out, BarometerMeasurement{
                    .pressure = pressure + drift_ + gaussian(params_.noise_stddev),
                    .temperature = temperature - 273.15,
                });
  }

 private:
  Vec3 position_;
  BarometerParams params_;
  double dt_;
  double drift_ = 0.0;
};

}  // namespace

std::string_view sensor_type(const SensorSpec& sensor) {
  return std::holds_alternative<ImuParams>(sensor.settings) ? "imu" : "barometer";
}

std::string_view sensor_format(const SensorSpec& sensor) {
  return std::holds_alternative<ImuParams>(sensor.settings) ? "imu/1" : "barometer/1";
}

std::unique_ptr<Sensor> make_sensor(const SensorSpec& spec, double sample_interval) {
  if (const auto* imu = std::get_if<ImuParams>(&spec.settings)) {
    return std::make_unique<Imu>(spec, *imu, sample_interval);
  }
  return std::make_unique<Barometer>(spec, std::get<BarometerParams>(spec.settings), sample_interval);
}

SensorSuite::SensorSuite(const std::vector<SensorSpec>& sensors, double step_size, std::uint64_t seed)
    : step_size_{step_size}, seed_{seed} {
  for (const SensorSpec& spec : sensors) {
    const double interval = spec.rate > 0.0 ? 1.0 / spec.rate : step_size;
    names_.push_back(spec.name);
    sensors_.push_back({
        .sensor = make_sensor(spec, interval),
        .interval = interval,
        .delay_steps = static_cast<std::uint64_t>(std::ceil(spec.latency / step_size - 1e-9)),
        .samples = 0,
        .pending = {},
        .latest = std::nullopt,
    });
  }
  reset();
}

void SensorSuite::reset() {
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    Scheduled& scheduled = sensors_[i];
    scheduled.sensor->reset(mix(seed_ ^ hash(names_[i])));
    scheduled.samples = 0;
    scheduled.pending.clear();
    scheduled.latest.reset();
  }
  delivered_.clear();
}

std::uint64_t SensorSuite::sample_step(const Scheduled& scheduled, std::uint64_t sample) const {
  // The first step at or after the sample's time, forgiving rounding.
  return static_cast<std::uint64_t>(
      std::ceil(static_cast<double>(sample) * scheduled.interval / step_size_ - 1e-9));
}

void SensorSuite::update(const VehicleState& truth, std::uint64_t step) {
  delivered_.clear();
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    Scheduled& scheduled = sensors_[i];
    // At most one sample a step, however fast the sensor.
    if (sample_step(scheduled, scheduled.samples) <= step) {
      Measurement measurement{.sensor = i, .sample_step = step, .data = {}};
      scheduled.sensor->sample(truth, measurement.data);
      scheduled.pending.push_back(std::move(measurement));
      while (sample_step(scheduled, scheduled.samples) <= step) {
        ++scheduled.samples;
      }
    }
    while (!scheduled.pending.empty() && scheduled.pending.front().sample_step + scheduled.delay_steps <= step) {
      scheduled.latest = std::move(scheduled.pending.front());
      scheduled.pending.pop_front();
      delivered_.push_back(*scheduled.latest);
    }
  }
}

const Measurement* SensorSuite::latest(std::size_t sensor) const {
  return sensor < sensors_.size() && sensors_[sensor].latest ? &*sensors_[sensor].latest : nullptr;
}

}  // namespace sim
