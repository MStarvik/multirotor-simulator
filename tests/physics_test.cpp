// Checks of how vehicles move and collide.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <print>
#include <source_location>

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

void run(sim::Simulation& simulation, double seconds) {
  const auto steps = static_cast<int>(std::lround(seconds / simulation.step_size()));
  for (int i = 0; i < steps; ++i) {
    simulation.step();
  }
}

// The default frame rests on the bottom of its central body.
constexpr double resting_height = 0.025;  // m, of the center of mass.

void test_resting() {
  sim::Simulation simulation;
  simulation.add_vehicle(sim::make_multirotor({}));
  const sim::VehicleState& state = simulation.vehicles()[0].state();
  check(near(state.position.z, -resting_height, 1e-6), "a vehicle placed at 0 is put on the ground");
  check(state.on_ground, "a vehicle placed on the ground starts on it");

  run(simulation, 2.0);
  check(near(state.position.z, -resting_height, 0.002), "a vehicle rests on the ground");
  check(sim::norm(state.velocity) < 1e-3 && sim::norm(state.angular_velocity) < 1e-3, "a resting vehicle stays still");
  check(state.on_ground, "a resting vehicle is on the ground");
}

void test_landing() {
  sim::Simulation simulation;
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -2.0}});
  const sim::VehicleState& state = simulation.vehicles()[0].state();
  check(!state.on_ground, "a vehicle placed in the air isn't on the ground");
  run(simulation, 0.1);
  check(!state.on_ground && state.velocity.z > 0.5, "a vehicle without thrust falls");

  run(simulation, 2.0);
  check(near(state.position.z, -resting_height, 0.002), "a falling vehicle stops on the ground");
  check(state.on_ground, "a landed vehicle is on the ground");
  const sim::Euler attitude = sim::to_euler(state.attitude);
  check(std::abs(attitude.roll) < 1e-3 && std::abs(attitude.pitch) < 1e-3, "a level vehicle lands level");
}

// One vehicle dropped onto another comes to rest on it: its arms on the propellers
// of the one below.
void test_vehicles_collide() {
  sim::Simulation simulation;
  simulation.add_vehicle(sim::make_multirotor({}));
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -1.0}});
  run(simulation, 2.0);
  const sim::VehicleState& below = simulation.vehicles()[0].state();
  const sim::VehicleState& above = simulation.vehicles()[1].state();
  check(near(below.position.z, -resting_height, 0.002), "the vehicle below stays on the ground");
  check(above.position.z < below.position.z - 0.03, "the vehicle above stays on top");
  check(sim::norm(above.velocity) < 1e-3 && sim::norm(above.angular_velocity) < 1e-2,
        "the vehicle above comes to rest");
  check(above.on_ground, "a vehicle resting on another counts as on the ground");
}

// Contacts don't carry over a reset, so the run after it is the same as the first.
void test_reset() {
  sim::Simulation simulation;
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -0.5}});
  const auto fly = [&simulation] {
    sim::MotorCommands commands{};
    commands.fill(0.3);
    simulation.set_motor_commands(0, commands);
    run(simulation, 1.0);
    return simulation.vehicles()[0].state();
  };
  const sim::VehicleState first = fly();
  simulation.reset();
  const sim::VehicleState second = fly();
  check(first.position.x == second.position.x && first.position.y == second.position.y &&
            first.position.z == second.position.z && first.attitude.w == second.attitude.w,
        "a reset run repeats the first");
}

}  // namespace

int main() {
  test_resting();
  test_landing();
  test_vehicles_collide();
  test_reset();
  if (failures == 0) {
    std::println("All physics checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
