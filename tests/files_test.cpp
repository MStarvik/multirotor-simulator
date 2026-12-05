// Checks of reading and writing vehicle and scene files.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <print>
#include <source_location>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

#include "assets/sha256.hpp"
#include "files/scene_file.hpp"
#include "files/vehicle_file.hpp"
#include "sim/multirotor.hpp"

namespace {

int failures = 0;

void check(bool condition, const char* what, std::source_location where = std::source_location::current()) {
  if (!condition) {
    std::println(stderr, "{}:{}: check failed: {}", where.file_name(), where.line(), what);
    ++failures;
  }
}

bool near(double a, double b) { return std::abs(a - b) <= 1e-8 * std::max(1.0, std::abs(b)); }
bool near(const sim::Vec3& a, const sim::Vec3& b) { return sim::norm(a - b) < 1e-8; }

// The error parsing `text` gives, or empty if it parses.
template <typename Parse>
std::string error_of(Parse parse) {
  try {
    parse();
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  return {};
}

std::string vehicle_error(const std::string& text) {
  return error_of([&] { (void)sim::files::parse_vehicle(text); });
}

std::string scene_error(const std::string& text) {
  return error_of([&] { (void)sim::files::parse_scene(text, "."); });
}

// A written vehicle file reads back as the vehicle it was written from.
void test_round_trip() {
  sim::SymmetricFrame frame;
  frame.rotor_count = 6;
  frame.arm_length = 0.3;
  const sim::MultirotorModel model = sim::make_multirotor(frame);
  const sim::MultirotorModel read = sim::files::parse_vehicle(sim::files::write_vehicle(model)).model;
  check(read.body.mass == model.body.mass && read.body.inertia.z == model.body.inertia.z &&
            read.body.angular_drag == model.body.angular_drag,
        "the body reads back");
  check(read.propulsion.thrust_coefficient == model.propulsion.thrust_coefficient &&
            read.propulsion.propeller_radius == model.propulsion.propeller_radius,
        "the propulsion reads back");
  check(read.rotors.size() == 6, "the rotors read back");
  bool rotors_equal = true;
  for (std::size_t i = 0; i < read.rotors.size(); ++i) {
    rotors_equal = rotors_equal && near(read.rotors[i].position, model.rotors[i].position) &&
                   read.rotors[i].spin == model.rotors[i].spin;
  }
  check(rotors_equal, "each rotor reads back");
  check(read.collision.size() == model.collision.size(), "the collision shapes read back");
  bool shapes_equal = true;
  for (std::size_t i = 0; i < read.collision.size(); ++i) {
    const sim::CollisionShape& a = read.collision[i];
    const sim::CollisionShape& b = model.collision[i];
    const sim::Vec3 x{1.0, 0.0, 0.0};
    shapes_equal = shapes_equal && a.kind == b.kind && near(a.position, b.position) && near(a.size, b.size) &&
                   near(sim::rotate(a.rotation, x), sim::rotate(b.rotation, x));
  }
  check(shapes_equal, "each collision shape reads back");
  bool sensors_equal = read.sensors.size() == model.sensors.size();
  for (std::size_t i = 0; sensors_equal && i < read.sensors.size(); ++i) {
    const sim::SensorSpec& a = read.sensors[i];
    const sim::SensorSpec& b = model.sensors[i];
    sensors_equal = a.name == b.name && a.rate == b.rate && a.latency == b.latency &&
                    sim::sensor_type(a) == sim::sensor_type(b);
  }
  check(sensors_equal, "the sensors read back");
}

const std::string minimal_vehicle_body = R"(
  <body mass="1" inertia="0.01 0.01 0.02"/>
  <propulsion thrust_coefficient="5e-6" torque_coefficient="8e-8" max_rotor_speed="1000"
              motor_time_constant="0.03" propeller_radius="0.1"/>
  <rotor position="0.1 0.1 0" spin="cw"/>
  <collision><box size="0.1 0.1 0.05"/></collision>
  <sensor type="imu"/>
  <sensor type="barometer" rate="50"/>
)";

std::string vehicle(std::string_view body) {
  return std::string{R"(<vehicle xmlns="urn:multirotor-sim:1">)"} + std::string{body} + "</vehicle>";
}

void test_vehicle_errors() {
  check(vehicle_error(vehicle(minimal_vehicle_body)).empty(), "a minimal vehicle is valid");
  check(vehicle_error(R"(<vehicle>)" + minimal_vehicle_body + "</vehicle>").contains("xmlns"),
        "a vehicle needs the namespace");
  check(vehicle_error(vehicle(minimal_vehicle_body + "<wing/>")).contains("line 9: <wing>"),
        "an unknown element is refused, with its line");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<x:wing xmlns:x="urn:other"/>)")).contains("namespace"),
        "an element from a namespace no module provides is refused");
  std::string typo = minimal_vehicle_body;
  typo.replace(typo.find("mass="), 4, "mas");
  check(vehicle_error(vehicle(typo)).contains("needs a mass"), "a missing attribute is refused");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<rotor position="0 0 0" spin="up"/>)")).contains("spin"),
        "a bad spin is refused");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<sensor type="imu"/>)")).contains("two sensors named 'imu'"),
        "two sensors of a type need names apart");
  const sim::MultirotorModel two_imus = sim::files::parse_vehicle(vehicle(
      minimal_vehicle_body +
      R"(<sensor type="imu" name="imu2" rate="400" latency="0.002" position="0.1 0 0" rpy="0 0 1.5"/>)")).model;
  check(two_imus.sensors.size() == 3 && two_imus.sensors[2].rate == 400.0 && two_imus.sensors[2].latency == 0.002 &&
            two_imus.sensors[2].position.x == 0.1 &&
            std::abs(sim::to_euler(two_imus.sensors[2].attitude).yaw - 1.5) < 1e-12,
        "a sensor has a name, rate, latency and mounting");
  check(sim::files::parse_vehicle(vehicle(minimal_vehicle_body.substr(0, minimal_vehicle_body.find("<sensor")))).model
            .sensors.empty(),
        "a vehicle needs no sensors");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<sensor type="imu" name="x" rate="-1"/>)")).contains("negative"),
        "a sensor's rate can't be negative");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<sensor type="lidar"/>)")).contains("no sensor type"),
        "an unknown sensor type is refused");
  std::string bad_number = minimal_vehicle_body;
  bad_number.replace(bad_number.find("0.01 0.01 0.02"), 14, "0.01 x 0.02");
  check(vehicle_error(vehicle(bad_number)).contains("isn't a number"), "a bad number is refused");
  std::string heavy = minimal_vehicle_body;
  heavy.replace(heavy.find("mass=\"1\""), 8, "mass=\"0\"");
  check(vehicle_error(vehicle(heavy)).contains("mass and inertia must be positive"),
        "the model is validated");
  check(vehicle_error(vehicle(minimal_vehicle_body + "<rotor")).contains("line"),
        "malformed XML is refused with its line");
}

void test_scene(const std::filesystem::path& directory) {
  std::filesystem::create_directories(directory);
  std::ofstream{directory / "quad.xml"} << sim::files::write_vehicle(sim::make_multirotor({}));
  std::ofstream{directory / "scene.xml"} << R"(<scene xmlns="urn:multirotor-sim:1">
  <vehicle name="alpha" file="quad.xml" position="1 2 -3" yaw="1.5"/>
  <vehicle name="bravo">)" + minimal_vehicle_body + R"(</vehicle>
  <obstacle name="wall" shape="box" position="5 0 0" size="0.3 6 3" yaw="0.1" color="1 0.5 0"/>
  <obstacle name="pole" shape="cylinder" position="3 3 0" diameter="0.4" height="4"/>
  <obstacle name="crate" shape="box" size="0.5 0.5 0.5" mass="2.5"/>
  <terrain file="hills.txt" size="30 20" center="5 -1" color="0.2 0.3 0.1"/>
</scene>)";
  std::ofstream{directory / "hills.txt"} << "# A ridge to the north.\n0 1 2.5\n\n0 0.5 0  \r\n";
  const sim::files::SceneFile scene = sim::files::load_scene(directory / "scene.xml");
  std::filesystem::remove(directory / "quad.xml");
  std::filesystem::remove(directory / "scene.xml");
  std::filesystem::remove(directory / "hills.txt");

  check(scene.vehicles.size() == 2 && scene.vehicles[0].name == "alpha" && scene.vehicles[1].name == "bravo",
        "the scene has its vehicles");
  check(near(scene.vehicles[0].initial_state.position, {1.0, 2.0, -3.0}) &&
            near(sim::to_euler(scene.vehicles[0].initial_state.attitude).yaw, 1.5),
        "a vehicle starts where the scene puts it");
  check(scene.vehicles[0].model.rotors.size() == 4, "a vehicle from a file");
  check(scene.vehicles[1].model.rotors.size() == 1, "a vehicle given inline");
  check(scene.obstacles.size() == 3 && scene.obstacles[0].size.y == 6.0 && scene.obstacles[0].color[1] == 0.5f &&
            scene.obstacles[1].shape == sim::runtime::ObstacleShape::cylinder && scene.obstacles[1].size.x == 0.4,
        "the scene has its obstacles");
  check(scene.obstacles[0].mass == 0.0 && scene.obstacles[2].mass == 2.5, "obstacles are fixed unless given a mass");
  check(scene.terrain.has_value(), "the scene has its terrain");
  if (scene.terrain) {
    const sim::TerrainGeometry& terrain = scene.terrain->geometry;
    check(terrain.rows == 2 && terrain.columns == 3 && terrain.height(0, 2) == 2.5 && terrain.height(1, 1) == 0.5,
          "terrain has the heights of its file, row by row");
    check(terrain.length == 30.0 && terrain.width == 20.0 && terrain.north == 5.0 && terrain.east == -1.0 &&
              scene.terrain->color[2] == 0.1f,
          "terrain has its size, center and color");
    check(terrain.sample_north(0) == 20.0 && terrain.sample_east(2) == 9.0, "the first row is the northernmost");
  }

  const auto scene_with = [](std::string_view body) {
    return std::string{R"(<scene xmlns="urn:multirotor-sim:1">)"} + std::string{body} + "</scene>";
  };
  check(scene_error(scene_with(R"(<obstacle name="a" shape="box" size="1 1 1"/><obstacle name="a" shape="box" size="1 1 1"/>)"))
            .contains("two obstacles named 'a'"),
        "obstacle names are unique");
  check(scene_error(scene_with(R"(<obstacle name="a" shape="cone" size="1 1 1"/>)")).contains("box or cylinder"),
        "an obstacle's shape is a box or a cylinder");
  check(scene_error(scene_with(R"(<obstacle name="a/b" shape="box" size="1 1 1"/>)")).contains("invalid name"),
        "names are valid");
  check(scene_error(scene_with(R"(<vehicle name="a" position="0 0 1">)" + minimal_vehicle_body + "</vehicle>"))
            .contains("below the ground"),
        "a vehicle can't start underground");
  check(scene_error(scene_with(R"(<vehicle name="a" file="x.xml">)" + minimal_vehicle_body + "</vehicle>"))
            .contains("not both"),
        "a vehicle is either from a file or inline");
  check(scene_error(scene_with(R"(<obstacle name="a" shape="box" size="1 1 1" mass="-1"/>)")).contains("mass"),
        "an obstacle's mass can't be negative");
  check(scene_error(scene_with(R"(<terrain file="x.txt"/>)")).contains("needs a size"), "terrain needs a size");
  check(scene_error(scene_with(R"(<terrain file="x.txt" size="1 1 1"/>)")).contains("two numbers"),
        "terrain's size is two numbers");
  check(scene_error(scene_with(R"(<terrain file="x.txt" size="0 1"/>)")).contains("positive"),
        "terrain's size is positive");
}

std::string heights_error(std::string_view text) {
  return error_of([&] {
    sim::TerrainGeometry terrain;
    sim::files::parse_heights(text, terrain);
  });
}

// A vehicle's visual names a .glb next to its file, or an asset by name.
void test_visuals(const std::filesystem::path& directory) {
  std::filesystem::create_directories(directory);
  const std::string mesh = "pretend this is a mesh";
  std::ofstream{directory / "body.glb"} << mesh;
  std::ofstream{directory / "with-mesh.xml"}
      << vehicle(minimal_vehicle_body + R"(<visual asset="body.glb" scale="2 2 1" tint="1 0.5 0.5"/>)");
  std::ofstream{directory / "missing-mesh.xml"} << vehicle(minimal_vehicle_body + R"(<visual asset="none.glb"/>)");
  const sim::files::Vehicle loaded = sim::files::load_vehicle(directory / "with-mesh.xml");
  const sim::assets::AssetId id = sim::assets::sha256(std::as_bytes(std::span{mesh}));
  check(loaded.visual && loaded.visual->asset == id && loaded.visual->scale.x == 2.0 && loaded.visual->tint[1] == 0.5f,
        "a visual names a .glb next to the vehicle file");
  check(loaded.assets.size() == 1 && loaded.assets.contains(id), "the .glb's contents come with it, to add as an asset");
  bool unreadable = false;
  try {
    (void)sim::files::load_vehicle(directory / "missing-mesh.xml");
  } catch (const std::runtime_error&) {
    unreadable = true;
  }
  check(unreadable, "a .glb that isn't there is an error");
  for (const char* name : {"body.glb", "with-mesh.xml", "missing-mesh.xml"}) {
    std::filesystem::remove(directory / name);
  }

  // Text, as sent to the simulator, names assets.
  const std::string by_name = vehicle(minimal_vehicle_body + "<visual asset=\"" + sim::assets::to_string(id) + "\"/>");
  const sim::files::Vehicle parsed = sim::files::parse_vehicle(by_name);
  check(parsed.visual && parsed.visual->asset == id && parsed.assets.empty(), "a visual names an asset");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<visual asset="body.glb"/>)")).contains("asset's name"),
        "text can't name a file");
  check(vehicle_error(vehicle(minimal_vehicle_body + R"(<visual asset="body.glb" scale="0 1 1"/>)"))
            .contains("scale must be positive"),
        "a visual's scale is positive");
  const std::string written = sim::files::write_vehicle(parsed.model, parsed.visual);
  check(sim::files::parse_vehicle(written).visual->asset == id, "a visual is written");
}

void test_heights() {
  check(heights_error("0 0\n0 0").empty(), "a two by two grid is valid");
  check(heights_error("0 0 0\n0 0").contains("line 2: a row of 2 heights, after rows of 3"),
        "rows are the same length");
  check(heights_error("0 0\n0 -1").contains("line 2: heights can't be negative"), "heights aren't negative");
  check(heights_error("0 0\n0 x").contains("\"x\" isn't a number"), "heights are numbers");
  check(heights_error("0 0\n0 0 # flat").contains("isn't a number"), "comments take a whole line");
  check(heights_error("0 0 0").contains("at least 2 rows"), "a grid has two rows");
  check(heights_error("0\n0").contains("at least 2 rows and columns"), "and two columns");
  std::string wide(2 * 257, ' ');
  for (std::size_t i = 0; i < wide.size(); i += 2) {
    wide[i] = '0';
  }
  check(heights_error(wide + "\n" + wide).contains("at most 256"), "a grid has at most 256 columns");
}

}  // namespace

// Takes a directory to write files in.
int main(int argc, char** argv) {
  if (argc != 2) {
    std::println(stderr, "usage: {} DIRECTORY", argv[0]);
    return EXIT_FAILURE;
  }
  test_round_trip();
  test_vehicle_errors();
  test_scene(argv[1]);
  test_visuals(argv[1]);
  test_heights();
  if (failures == 0) {
    std::println("All file checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
