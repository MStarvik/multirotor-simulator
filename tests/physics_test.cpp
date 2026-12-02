// Checks of how vehicles move and collide.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <print>
#include <source_location>
#include <stdexcept>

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

void test_landing_on_obstacles() {
  sim::Simulation simulation;
  simulation.add_obstacle({.shape = sim::ObstacleShape::box, .size = {1.0, 1.0, 1.0}});
  simulation.add_obstacle(
      {.shape = sim::ObstacleShape::cylinder, .position = {5.0, 0.0, 0.0}, .size = {1.0, 0.0, 2.0}});
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -3.0}});
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {5.0, 0.0, -3.0}});
  run(simulation, 2.0);
  const sim::VehicleState& on_box = simulation.vehicles()[0].state();
  const sim::VehicleState& on_cylinder = simulation.vehicles()[1].state();
  check(near(on_box.position.z, -1.0 - resting_height, 0.002), "a vehicle lands on top of a box");
  check(near(on_cylinder.position.z, -2.0 - resting_height, 0.002), "a vehicle lands on top of a cylinder");
  check(on_box.on_ground && on_cylinder.on_ground, "a vehicle on an obstacle counts as on the ground");
}

// A vehicle thrown at a wall bounces off it rather than passing through.
void test_wall() {
  sim::Simulation simulation;
  simulation.add_obstacle({.position = {1.0, 0.0, 0.0}, .size = {0.1, 4.0, 3.0}});
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -1.5}, .velocity = {10.0, 0.0, 0.0}});
  const sim::VehicleState& state = simulation.vehicles()[0].state();
  double farthest = 0.0;
  for (int i = 0; i < 1000; ++i) {
    simulation.step();
    farthest = std::max(farthest, state.position.x);
  }
  check(farthest < 0.95, "a fast vehicle doesn't pass into a thin wall");
  check(state.position.x < 0.95 && near(state.position.z, -resting_height, 0.05), "it falls to the ground in front");
}

// Moving or removing an obstacle takes it from under a vehicle resting on it.
void test_changing_obstacles() {
  sim::Simulation simulation;
  simulation.add_obstacle({.size = {1.0, 1.0, 1.0}});
  simulation.add_obstacle({.size = {1.0, 1.0, 1.0}});
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -2.0}});
  const sim::VehicleState& state = simulation.vehicles()[0].state();
  run(simulation, 1.0);
  check(near(state.position.z, -1.0 - resting_height, 0.002), "a vehicle rests on two boxes in one place");

  simulation.set_obstacle(0, {.position = {5.0, 0.0, 0.0}, .size = {1.0, 1.0, 1.0}});
  simulation.remove_obstacle(1);
  check(simulation.obstacles().size() == 1 && simulation.obstacles()[0].position.x == 5.0,
        "the simulation keeps the obstacles as changed");
  run(simulation, 1.0);
  check(near(state.position.z, -resting_height, 0.002), "the vehicle falls once nothing is under it");

  // A reset puts the vehicle back where it started, over the place the box was.
  simulation.reset();
  check(simulation.obstacles().size() == 1, "a reset keeps the obstacles");
  run(simulation, 1.0);
  check(near(state.position.z, -resting_height, 0.002), "a reset doesn't bring back a moved obstacle");
}

// A vehicle found inside an obstacle is lifted onto it, without changing where a
// reset puts it.
void test_overlapping_obstacles() {
  sim::Simulation simulation;
  simulation.add_obstacle({.position = {5.0, 0.0, 0.0}, .size = {1.0, 1.0, 1.0}});
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {5.0, 0.0, -0.5}});
  check(near(simulation.vehicles()[0].state().position.z, -1.0 - resting_height, 1e-6),
        "a vehicle placed inside an obstacle is lifted onto its top");

  simulation.add_vehicle(sim::make_multirotor({}));
  const sim::VehicleState& state = simulation.vehicles()[1].state();
  simulation.add_obstacle({.size = {2.0, 2.0, 1.0}});
  check(near(state.position.z, -1.0 - resting_height, 1e-6) && state.on_ground,
        "an obstacle placed on a vehicle lifts it onto its top");

  simulation.set_obstacle(1, {.size = {2.0, 2.0, 2.0}});
  check(near(state.position.z, -2.0 - resting_height, 1e-6), "an obstacle grown under a vehicle lifts it");
  run(simulation, 0.5);
  check(near(state.position.z, -2.0 - resting_height, 0.002), "the lifted vehicle rests there");

  simulation.reset();
  check(near(state.position.z, -2.0 - resting_height, 1e-6), "a reset into an obstacle lifts the vehicle onto it");
  simulation.remove_obstacle(1);
  simulation.reset();
  check(near(state.position.z, -resting_height, 1e-6), "once the obstacle is gone, a reset puts it back on the ground");
}

void test_invalid_obstacles() {
  sim::Simulation simulation;
  const auto refused = [&simulation](const sim::ObstacleGeometry& obstacle) {
    try {
      simulation.add_obstacle(obstacle);
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  check(refused({.size = {1.0, 0.0, 1.0}}), "a box needs a width");
  check(!refused({.shape = sim::ObstacleShape::cylinder, .size = {1.0, 0.0, 1.0}}), "a cylinder doesn't");
  check(refused({.size = {1.0, 1.0, -1.0}}), "a negative height is refused");
  check(refused({.yaw = std::nan("")}), "a yaw that isn't a number is refused");
  check(simulation.obstacles().size() == 1, "only the valid obstacle is added");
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
  test_landing_on_obstacles();
  test_wall();
  test_changing_obstacles();
  test_overlapping_obstacles();
  test_invalid_obstacles();
  test_reset();
  if (failures == 0) {
    std::println("All physics checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
