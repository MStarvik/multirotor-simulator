// Checks of how vehicles and pushable obstacles move and collide.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <print>
#include <source_location>
#include <stdexcept>
#include <utility>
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
  check(refused({.mass = -1.0}), "a negative mass is refused");
  check(refused({.mass = std::nan("")}), "a mass that isn't a number is refused");
  check(simulation.obstacles().size() == 1, "only the valid obstacle is added");
}

bool same(const sim::Pose& a, const sim::Pose& b) {
  return a.position.x == b.position.x && a.position.y == b.position.y && a.position.z == b.position.z &&
         a.attitude.w == b.attitude.w && a.attitude.x == b.attitude.x && a.attitude.y == b.attitude.y &&
         a.attitude.z == b.attitude.z;
}

bool near(const sim::Pose& a, const sim::Pose& b, double tolerance) {
  const sim::Quat difference = a.attitude * sim::conjugate(b.attitude);
  return sim::norm(a.position - b.position) <= tolerance && std::abs(difference.w) >= 1.0 - tolerance;
}

sim::Pose placed(const sim::ObstacleGeometry& obstacle) {
  return {.position = obstacle.position, .attitude = sim::from_euler({.yaw = obstacle.yaw})};
}

// A pushable obstacle falls, and comes to rest on the ground, on fixed obstacles
// and on other pushable ones.
void test_pushable_falls() {
  sim::Simulation simulation;
  const sim::ObstacleGeometry box{.position = {0.0, 0.0, -2.0}, .size = {0.5, 0.5, 0.5}, .yaw = 0.3, .mass = 2.0};
  const sim::ObstacleGeometry drum{
      .shape = sim::ObstacleShape::cylinder, .position = {3.0, 0.0, -1.0}, .size = {0.6, 0.0, 0.8}, .mass = 5.0};
  simulation.add_obstacle(box);
  simulation.add_obstacle(drum);
  simulation.add_obstacle({.position = {3.0, 0.0, 0.0}, .size = {1.0, 1.0, 0.5}});  // Fixed, under the drum.
  check(near(simulation.obstacle_pose(0), placed(box), 1e-6), "a pushable obstacle starts where it is placed");
  run(simulation, 2.0);
  check(near(simulation.obstacle_pose(0), placed({.position = {0.0, 0.0, 0.0}, .yaw = 0.3}), 0.002),
        "a pushable box falls onto the ground, upright and facing the same way");
  check(near(simulation.obstacle_pose(1), placed({.position = {3.0, 0.0, -0.5}}), 0.002),
        "a pushable cylinder falls onto a fixed obstacle");
  check(same(simulation.obstacle_pose(2), placed(simulation.obstacles()[2])), "a fixed obstacle stays where it is");

  // One placed in another stands on it; one placed below the ground stands on it.
  simulation.add_obstacle({.position = {0.0, 0.0, 0.0}, .size = {0.5, 0.5, 0.5}, .mass = 1.0});
  simulation.add_obstacle({.position = {-3.0, 0.0, 0.4}, .size = {0.5, 0.5, 0.5}, .mass = 1.0});
  check(near(simulation.obstacle_pose(3).position.z, -0.5, 0.003), "a pushable obstacle placed in another is lifted");
  check(near(simulation.obstacle_pose(4).position.z, 0.0, 1e-6), "one placed below the ground is put on it");
  run(simulation, 1.0);
  check(near(simulation.obstacle_pose(3).position.z, -0.5, 0.003), "and stays on top");
}

// A vehicle flown into a pushable box pushes it along; a fixed one stays put.
void test_pushing() {
  for (const double mass : {0.0, 1.0}) {
    sim::Simulation simulation;
    const sim::ObstacleGeometry box{.position = {1.0, 0.0, 0.0}, .size = {0.4, 0.4, 0.4}, .mass = mass};
    simulation.add_obstacle(box);
    simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -0.2}, .velocity = {6.0, 0.0, 0.0}});
    run(simulation, 1.0);
    const sim::Pose pose = simulation.obstacle_pose(0);
    if (mass > 0.0) {
      check(pose.position.x > 1.2, "a vehicle pushes a pushable box");
      check(near(pose.position.z, 0.0, 0.01), "the box stays on the ground");
    } else {
      check(same(pose, placed(box)), "a fixed box doesn't move");
      check(simulation.vehicles()[0].state().position.x < 0.85, "and stops the vehicle");
    }
  }
}

// Setting a pushed obstacle again puts it where it is set, at rest; a reset puts
// it back where it was last set.
void test_replacing_pushed() {
  sim::Simulation simulation;
  simulation.add_obstacle({.position = {0.0, 0.0, -1.0}, .size = {0.5, 0.5, 0.5}, .mass = 1.0});
  run(simulation, 0.5);  // Falling.
  const sim::ObstacleGeometry moved{.position = {4.0, 2.0, 0.0}, .size = {0.5, 0.5, 0.5}, .yaw = 1.0, .mass = 1.0};
  simulation.set_obstacle(0, moved);
  check(near(simulation.obstacle_pose(0), placed(moved), 1e-6), "a pushable obstacle set again is where it is set");
  run(simulation, 0.5);
  check(near(simulation.obstacle_pose(0), placed(moved), 0.002), "and stays there, at rest");
  simulation.set_obstacle(0, {.position = {4.0, 2.0, -1.0}, .size = {0.5, 0.5, 0.5}, .mass = 1.0});
  run(simulation, 1.0);
  simulation.reset();
  check(near(simulation.obstacle_pose(0).position.z, -1.0, 1e-6), "a reset puts it back where it was set");

  // Long enough at rest for the physics to stop moving it, until what holds it up
  // goes.
  simulation.add_obstacle({.position = {4.0, 2.0, 0.0}, .size = {1.0, 1.0, 1.0}});
  run(simulation, 3.0);
  check(near(simulation.obstacle_pose(0).position.z, -1.0, 0.002), "a pushable obstacle rests on a fixed one");
  simulation.remove_obstacle(1);
  run(simulation, 1.0);
  check(near(simulation.obstacle_pose(0).position.z, 0.0, 0.002), "and falls once it is removed");
}

// Contacts don't carry over a reset, and pushed obstacles go back where they were
// placed, so the run after it is the same as the first.
void test_reset() {
  sim::Simulation simulation;
  // In the vehicle's way, and on top of each other.
  simulation.add_obstacle({.position = {0.6, 0.0, 0.0}, .size = {0.3, 0.3, 0.6}, .mass = 0.5});
  simulation.add_obstacle({.position = {0.6, 0.0, -0.6}, .size = {0.3, 0.3, 0.3}, .mass = 0.2});
  simulation.add_obstacle({.shape = sim::ObstacleShape::cylinder,
                           .position = {0.6, 0.6, 0.0},
                           .size = {0.3, 0.0, 0.8},
                           .mass = 1.0});
  simulation.add_vehicle(sim::make_multirotor({}), {.position = {0.0, 0.0, -0.5}, .velocity = {3.0, 0.5, 0.0}});
  std::vector<sim::Pose> start;
  for (std::size_t i = 0; i < simulation.obstacles().size(); ++i) {
    start.push_back(simulation.obstacle_pose(i));
  }
  const auto fly = [&simulation] {
    sim::MotorCommands commands{};
    commands.fill(0.3);
    simulation.set_motor_commands(0, commands);
    run(simulation, 1.0);
    std::vector<sim::Pose> poses;
    for (std::size_t i = 0; i < simulation.obstacles().size(); ++i) {
      poses.push_back(simulation.obstacle_pose(i));
    }
    return std::pair{simulation.vehicles()[0].state(), poses};
  };
  const auto [first, first_obstacles] = fly();
  check(!near(first_obstacles[0], start[0], 0.01), "the vehicle knocks an obstacle about");
  simulation.reset();
  bool back = true;
  for (std::size_t i = 0; i < start.size(); ++i) {
    back = back && same(simulation.obstacle_pose(i), start[i]);
  }
  check(back, "a reset puts pushed obstacles back where they started");
  const auto [second, second_obstacles] = fly();
  check(first.position.x == second.position.x && first.position.y == second.position.y &&
            first.position.z == second.position.z && first.attitude.w == second.attitude.w,
        "a reset run repeats the first");
  check(std::ranges::equal(first_obstacles, second_obstacles, same), "and so do the obstacles");
}

// Terrain 6 m square around the origin: 1 m high in the north half, and 1 m more
// in the east half, with slopes between.
sim::TerrainGeometry steps() {
  sim::TerrainGeometry terrain{.rows = 4, .columns = 4, .heights = {}, .length = 6.0, .width = 6.0};
  for (std::size_t row = 0; row < 4; ++row) {
    for (std::size_t column = 0; column < 4; ++column) {
      terrain.heights.push_back((row < 2 ? 1.0 : 0.0) + (column >= 2 ? 1.0 : 0.0));
    }
  }
  return terrain;
}

void test_terrain() {
  sim::Simulation simulation;
  simulation.set_terrain(steps());
  const std::array<std::pair<sim::Vec3, double>, 5> places{{
      {{1.5, 1.5, 0.0}, 2.0},  // North-east.
      {{2.0, -2.0, 0.0}, 1.0},
      {{-2.0, 2.0, 0.0}, 1.0},
      {{-2.0, -2.0, 0.0}, 0.0},
      {{10.0, 0.0, 0.0}, 0.0},  // Off the terrain.
  }};
  for (const auto& [position, height] : places) {
    simulation.add_vehicle(sim::make_multirotor({}), {.position = position});
  }
  bool lifted = true;
  for (std::size_t i = 0; i < places.size(); ++i) {
    lifted = lifted && near(simulation.vehicles()[i].state().position.z, -places[i].second - resting_height, 1e-4);
  }
  check(lifted, "a vehicle placed in the terrain is lifted onto it, north at the top of the grid");
  run(simulation, 1.0);
  bool resting = true;
  for (std::size_t i = 0; i < places.size(); ++i) {
    const sim::VehicleState& state = simulation.vehicles()[i].state();
    resting = resting && near(state.position.z, -places[i].second - resting_height, 0.002) && state.on_ground;
  }
  check(resting, "and rests on it");

  simulation.add_vehicle(sim::make_multirotor({}), {.position = {2.5, 2.5, -5.0}});
  simulation.add_obstacle({.position = {2.0, -2.0, 0.0}, .size = {0.5, 0.5, 0.5}, .mass = 1.0});
  check(near(simulation.obstacle_pose(0).position.z, -1.0, 1e-4), "a pushable obstacle is lifted onto the terrain");
  run(simulation, 2.0);
  check(near(simulation.vehicles()[5].state().position.z, -2.0 - resting_height, 0.002),
        "a vehicle lands on the terrain");
  check(near(simulation.obstacle_pose(0).position.z, -1.0, 0.002), "a pushable obstacle rests on it");

  simulation.reset();
  check(near(simulation.vehicles()[0].state().position.z, -2.0 - resting_height, 1e-4),
        "a reset puts a vehicle back onto the terrain");
  simulation.set_terrain(std::nullopt);
  run(simulation, 1.0);
  check(near(simulation.vehicles()[0].state().position.z, -resting_height, 0.002),
        "a vehicle falls once the terrain is gone");

  const auto refused = [&simulation](sim::TerrainGeometry terrain) {
    try {
      simulation.set_terrain(std::move(terrain));
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  sim::TerrainGeometry terrain = steps();
  terrain.heights[5] = -0.1;
  check(refused(terrain), "terrain can't go below the ground");
  terrain = steps();
  terrain.heights.pop_back();
  check(refused(terrain), "terrain needs every height");
  check(refused({.rows = 1, .columns = 2, .heights = {0.0, 0.0}}), "terrain needs two rows");
  check(!simulation.terrain(), "invalid terrain isn't set");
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
  test_pushable_falls();
  test_pushing();
  test_replacing_pushed();
  test_reset();
  test_terrain();
  if (failures == 0) {
    std::println("All physics checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
