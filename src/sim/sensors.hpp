#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <vector>

#include "sim/math.hpp"
#include "sim/sensor_spec.hpp"
#include "sim/vehicle_state.hpp"

namespace sim {

// Measures the true state. Noise comes from a seeded generator, so a run with the
// same seed and inputs is reproducible.
class Sensor {
 public:
  virtual ~Sensor() = default;
  virtual void reset(std::uint64_t seed) = 0;
  // Appends a measurement of `truth` to `out`.
  virtual void sample(const VehicleState& truth, std::vector<std::byte>& out) = 0;
};

// One of the built-in sensors, sampled every `sample_interval` seconds.
[[nodiscard]] std::unique_ptr<Sensor> make_sensor(const SensorSpec& spec, double sample_interval);

// All of a vehicle's sensors: each sampled at the first step at or after each of
// its sample times, and delivered at the first step at or after that time plus its
// latency.
class SensorSuite {
 public:
  // Each sensor's noise is seeded from `seed` and its name.
  SensorSuite(const std::vector<SensorSpec>& sensors, double step_size, std::uint64_t seed);

  // Back to before the first sample.
  void reset();
  // After step `step` (0 for the initial state, in order from there): samples the
  // sensors that are due, and delivers the measurements that are due.
  void update(const VehicleState& truth, std::uint64_t step);

  // The measurements delivered by the latest update, in the order of the sensors.
  [[nodiscard]] std::span<const Measurement> delivered() const { return delivered_; }
  // The latest measurement of each sensor delivered so far, or null.
  [[nodiscard]] const Measurement* latest(std::size_t sensor) const;

 private:
  struct Scheduled {
    std::unique_ptr<Sensor> sensor;
    double interval;               // s between samples.
    std::uint64_t delay_steps;     // From sampling to delivery.
    std::uint64_t samples = 0;     // Taken so far.
    std::deque<Measurement> pending;
    std::optional<Measurement> latest;
  };

  [[nodiscard]] std::uint64_t sample_step(const Scheduled& scheduled, std::uint64_t sample) const;

  double step_size_;
  std::uint64_t seed_;
  std::vector<std::string> names_;
  std::vector<Scheduled> sensors_;
  std::vector<Measurement> delivered_;
};

}  // namespace sim
