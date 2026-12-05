// Checks of the simulated sensors against what real ones would report, and of when
// they sample and deliver.

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <print>
#include <source_location>
#include <vector>

#include "sim/multirotor.hpp"
#include "sim/simulation.hpp"

namespace {

int failures = 0;

void check(bool condition, const char* what, std::source_location where = std::source_location::current()) {
  if (!condition) {
    std::println(stderr, "{}:{}: check failed: {}", where.file_name(), where.line(), what);
    ++failures;
  }
}

bool near(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

sim::Vec3 to_vec3(const double (&v)[3]) { return {v[0], v[1], v[2]}; }

// The default sensors: an IMU every step, then a barometer at 50 Hz.
constexpr std::size_t imu = 0;
constexpr std::size_t barometer = 1;

// Averages the sensors over many steps of a vehicle sitting on the ground.
void test_at_rest() {
  sim::Simulation simulation;
  simulation.add_vehicle(sim::make_multirotor({}));
  sim::Vec3 force_sum;
  sim::Vec3 rate_sum;
  double pressure_sum = 0.0;
  int imu_samples = 0;
  int pressure_samples = 0;
  constexpr int steps = 2000;
  for (int i = 0; i < steps; ++i) {
    simulation.step();
    for (const sim::Measurement& measurement : simulation.vehicles()[0].sensors().delivered()) {
      if (measurement.sensor == imu) {
        const auto reading = measurement.as<sim::ImuMeasurement>();
        force_sum += to_vec3(reading.specific_force);
        rate_sum += to_vec3(reading.angular_velocity);
        ++imu_samples;
      } else if (measurement.sensor == barometer) {
        pressure_sum += measurement.as<sim::BarometerMeasurement>().pressure;
        ++pressure_samples;
      }
    }
  }
  const sim::Vec3 force = force_sum / imu_samples;
  const sim::Vec3 rate = rate_sum / imu_samples;

  check(imu_samples == steps, "an IMU without a rate samples every step");
  // An accelerometer at rest measures the reaction to gravity: up, i.e. -z in FRD.
  check(near(force.x, 0.0, 0.05) && near(force.y, 0.0, 0.05), "accelerometer reads no horizontal force");
  check(near(force.z, -sim::gravity, 0.05), "accelerometer reads -g along body z at rest");
  check(near(rate.x, 0.0, 0.01) && near(rate.y, 0.0, 0.01) && near(rate.z, 0.0, 0.01),
        "gyroscope reads no rotation at rest");
  check(pressure_samples == 100, "barometer samples at 50 Hz");
  check(near(pressure_sum / pressure_samples, 101325.0, 5.0), "barometer reads sea-level pressure");
}

double pressure_of(const sim::Simulation& simulation, std::size_t sensor = barometer) {
  const sim::Measurement* latest = simulation.vehicles()[0].sensors().latest(sensor);
  return latest != nullptr ? latest->as<sim::BarometerMeasurement>().pressure : 0.0;
}

// Pressure drops by about 12 Pa per meter near sea level.
void test_barometer_altitude() {
  sim::VehicleState high_up;
  high_up.position.z = -100.0;
  sim::Simulation simulation;
  simulation.add_vehicle(sim::make_multirotor({}), high_up);
  check(near(pressure_of(simulation), 101325.0 - 1201.0, 10.0), "barometer reads about 1200 Pa less at 100 m");
}

// Without noise, and so exact.
sim::MultirotorModel quiet_model(std::vector<sim::SensorSpec> sensors) {
  sim::MultirotorModel model = sim::make_multirotor({});
  model.sensors = std::move(sensors);
  for (sim::SensorSpec& sensor : model.sensors) {
    if (auto* settings = std::get_if<sim::BarometerParams>(&sensor.settings)) {
      *settings = {.noise_stddev = 0.0, .drift_random_walk = 0.0, .ground_altitude = 0.0};
    } else {
      sensor.settings = sim::ImuParams{0.0, 0.0, 0.0, 0.0};
    }
  }
  return model;
}

// A sensor samples at the first step at or after each of its sample times, and
// delivers at the first step at or after that time plus its latency.
void test_schedule() {
  sim::Simulation simulation;
  simulation.add_vehicle(quiet_model({
      {.name = "slow", .rate = 30.0, .settings = sim::ImuParams{}},
      {.name = "late", .rate = 100.0, .latency = 0.0025, .settings = sim::ImuParams{}},
  }));
  std::vector<std::uint64_t> slow_steps;  // When "slow" delivered.
  std::vector<std::pair<std::uint64_t, std::uint64_t>> late;  // When "late" was sampled, and delivered.
  const auto collect = [&](std::uint64_t step) {
    for (const sim::Measurement& measurement : simulation.vehicles()[0].sensors().delivered()) {
      if (measurement.sensor == 0) {
        slow_steps.push_back(step);
      } else {
        late.emplace_back(measurement.sample_step, step);
      }
    }
  };
  collect(0);
  for (std::uint64_t step = 1; step <= 100; ++step) {
    simulation.step();
    collect(step);
  }
  check(slow_steps == std::vector<std::uint64_t>{0, 34, 67, 100}, "a 30 Hz sensor samples at 0, 33.3, 66.7 and 100 ms");
  check(late.size() == 10 && late.front() == std::pair<std::uint64_t, std::uint64_t>{0, 3} &&
            late.back() == std::pair<std::uint64_t, std::uint64_t>{90, 93},
        "a measurement is delivered after its latency, rounded up to a step");
}

// How a sensor is mounted changes what it measures.
void test_mounting() {
  sim::Simulation simulation;
  simulation.add_vehicle(quiet_model({
      {.name = "level", .settings = sim::ImuParams{}},
      {.name = "nose-up", .attitude = sim::from_euler({.pitch = std::numbers::pi / 2.0}), .settings = sim::ImuParams{}},
      {.name = "low", .settings = sim::BarometerParams{}},
      {.name = "high", .position = {0.0, 0.0, -10.0}, .settings = sim::BarometerParams{}},
  }));
  const sim::SensorSuite& sensors = simulation.vehicles()[0].sensors();
  const auto force = [&](std::size_t sensor) {
    return to_vec3(sensors.latest(sensor)->as<sim::ImuMeasurement>().specific_force);
  };
  check(near(force(0).z, -sim::gravity, 1e-6), "a level IMU reads gravity's reaction along -z");
  check(near(force(1).x, sim::gravity, 1e-6) && near(force(1).z, 0.0, 1e-6),
        "an IMU pitched up a quarter turn reads it along +x");
  check(near(pressure_of(simulation, 2) - pressure_of(simulation, 3), 120.0, 2.0),
        "a barometer mounted 10 m higher reads about 120 Pa less");
}

void test_determinism() {
  // The accelerometer reading of each of two vehicles after a while.
  const auto run = [](std::uint64_t seed) {
    sim::Simulation simulation{0.001, seed};
    simulation.add_vehicle(sim::make_multirotor({}), {}, "alpha");
    simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 2.0, 0.0}}, "bravo");
    for (int i = 0; i < 100; ++i) {
      simulation.step();
    }
    return std::array{simulation.vehicles()[0].sensors().latest(imu)->as<sim::ImuMeasurement>().specific_force[0],
                      simulation.vehicles()[1].sensors().latest(imu)->as<sim::ImuMeasurement>().specific_force[0]};
  };
  const auto first = run(7);
  check(first == run(7), "the same seed gives the same noise");
  check(first[0] != run(8)[0], "different seeds give different noise");
  check(first[0] != first[1], "vehicles get different noise");

  // By name, so a vehicle's noise doesn't depend on what else is there.
  sim::Simulation alone{0.001, 7};
  alone.add_vehicle(sim::make_multirotor({}), {}, "alpha");
  for (int i = 0; i < 100; ++i) {
    alone.step();
  }
  check(alone.vehicles()[0].sensors().latest(imu)->as<sim::ImuMeasurement>().specific_force[0] == first[0],
        "a vehicle's noise doesn't depend on the other vehicles");
}

}  // namespace

int main() {
  test_at_rest();
  test_barometer_altitude();
  test_schedule();
  test_mounting();
  test_determinism();
  if (failures == 0) {
    std::println("All sensor checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
