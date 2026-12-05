// Checks the MCP server: its JSON, the MCP handshake, and every tool against
// simulators running in this process, through the lines a client would send.
//
// Usage: mcp-test <directory for the simulators' sockets>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <memory>
#include <optional>
#include <print>
#include <source_location>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "ipc/sim_server.hpp"
#include "ipc/sitl_controller.hpp"
#include "mcp/json.hpp"
#include "mcp/server.hpp"
#include "mcp/simulators.hpp"
#include "mcp/tools.hpp"
#include "runtime/sim_runner.hpp"
#include "sim/multirotor.hpp"

namespace {

using sim::mcp::Json;

int failures = 0;

void check(bool condition, std::string_view what, std::source_location where = std::source_location::current()) {
  if (!condition) {
    std::println(stderr, "{}:{}: check failed: {}", where.file_name(), where.line(), what);
    ++failures;
  }
}

// Leaves the motors off; the vehicle just sits on the ground.
class IdleController final : public sim::runtime::FlightController {
 public:
  void reset() override {}
  void set_pilot_input(const sim::runtime::PilotInput&) override {}
  [[nodiscard]] std::optional<sim::MotorCommands> update(const sim::runtime::ControllerInput&) override {
    return sim::MotorCommands{};
  }
};

// A simulator in this process, with its socket where the MCP server looks for it.
// Its first vehicle, alpha, has a built-in flight controller; spawned ones wait for
// one on their SITL sockets, as in the real simulator.
class TestSimulator {
 public:
  explicit TestSimulator(const std::filesystem::path& directory)
      : runner_{0.001, 1,
                [directory](const sim::runtime::VehicleSpec& spec) -> std::unique_ptr<sim::runtime::FlightController> {
                  if (spec.name == "alpha") {
                    return std::make_unique<IdleController>();
                  }
                  return std::make_unique<sim::ipc::SitlController>(spec.name, spec.model, 0.001,
                                                                    directory / "vehicles" / (spec.name + ".sock"));
                },
                sim::runtime::AsFastAsPossible{}} {
    runner_.add_vehicle({.name = "alpha", .model = sim::make_multirotor({}), .initial_state = {}});
    server_ = std::make_unique<sim::ipc::SimServer>(directory / "sim.sock", runner_, assets_);
    thread_ = std::jthread{[this](std::stop_token stop) { runner_.run(stop); }};
  }

 private:
  sim::runtime::SimRunner runner_;
  sim::ipc::AssetStore assets_;
  std::unique_ptr<sim::ipc::SimServer> server_;
  std::jthread thread_;  // Last, so it stops first.
};

// Talks to the MCP server as a client would.
class Client {
 public:
  explicit Client(sim::mcp::Server& server) : server_{server} {}

  Json request(std::string_view method, Json params) {
    const std::string line =
        Json{Json::Object{{"jsonrpc", "2.0"}, {"id", next_id_++}, {"method", method}, {"params", std::move(params)}}}
            .dump();
    const std::optional<std::string> answer = server_.handle(line);
    return answer ? Json::parse(*answer) : Json{};
  }

  struct Result {
    std::string text;
    bool error = true;
  };

  Result call(std::string_view tool, std::string_view arguments = "{}") {
    const Json answer = request("tools/call", Json::Object{{"name", tool}, {"arguments", Json::parse(arguments)}});
    const Json* result = answer.find("result");
    if (result == nullptr) {
      return {.text = answer.dump(), .error = true};
    }
    return {.text = result->find("content")->as_array().at(0).find("text")->as_string(),
            .error = result->find("isError")->as_bool()};
  }

 private:
  sim::mcp::Server& server_;
  int next_id_ = 1;
};

void test_json() {
  const Json parsed = Json::parse(R"( {"a": [1, -2.5, 1e3, true, false, null], "b": "x\"\\\n\u00e9\ud83d\ude00"} )");
  check(parsed.find("a")->as_array().size() == 6, "arrays parse");
  check(parsed.find("a")->as_array()[2].as_number() == 1000.0, "exponents parse");
  check(parsed.find("b")->as_string() == "x\"\\\n\u00e9\U0001F600", "escapes and surrogate pairs parse");
  check(Json::parse(parsed.dump()).dump() == parsed.dump(), "what is written parses back the same");
  check(Json{Json::Object{{"z", 1}, {"a", 0.25}}}.dump() == R"({"z":1,"a":0.25})", "members keep their order");
  check(Json{-0.0}.dump() == "0" && Json{3.0}.dump() == "3", "whole numbers are written without a point");

  for (const std::string_view bad : {"", "{", "[1,]", "01", "1.", "\"\\x\"", "\"\\ud800\"", "nul", "1 2", "+1"}) {
    bool threw = false;
    try {
      [[maybe_unused]] const Json json = Json::parse(bad);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, std::format("malformed JSON is refused: {}", bad));
  }
  std::string deep(1000, '[');
  bool threw = false;
  try {
    [[maybe_unused]] const Json json = Json::parse(deep);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  check(threw, "deeply nested JSON is refused");
}

void test_protocol(sim::mcp::Server& server) {
  Client client{server};
  const Json initialized =
      client.request("initialize", Json::Object{{"protocolVersion", "2025-06-18"}, {"capabilities", Json::Object{}}});
  const Json* result = initialized.find("result");
  check(result != nullptr && result->find("protocolVersion")->as_string() == "2025-06-18",
        "a supported protocol version is accepted");
  check(result != nullptr && result->find("instructions")->as_string() == sim::mcp::instructions,
        "the instructions are sent");
  const Json newer = client.request("initialize", Json::Object{{"protocolVersion", "2099-01-01"}});
  check(newer.find("result")->find("protocolVersion")->as_string() == "2025-11-25",
        "an unknown protocol version is answered with the newest");

  check(!server.handle(R"({"jsonrpc":"2.0","method":"notifications/initialized"})"), "notifications aren't answered");
  check(client.request("ping", Json::Object{}).find("result") != nullptr, "pings are answered");
  check(client.request("resources/list", Json::Object{}).find("error")->find("code")->as_number() == -32601,
        "unknown methods are refused");
  check(Json::parse(*server.handle("{oops")).find("error")->find("code")->as_number() == -32700,
        "malformed lines are refused");

  const Json tools = client.request("tools/list", Json::Object{});
  const Json::Array& list = tools.find("result")->find("tools")->as_array();
  check(list.size() == 10, "there are ten tools");
  for (const Json& tool : list) {
    check(tool.find("inputSchema")->find("type")->as_string() == "object", "every tool has an object schema");
  }
  check(client.request("tools/call", Json::Object{{"name", "fly"}}).find("error") != nullptr,
        "an unknown tool is refused");
}

void test_tools(sim::mcp::Server& server, const std::filesystem::path& root) {
  Client client{server};

  Client::Result result = client.call("status");
  check(result.error && result.text.contains(R"(Several simulators are running: "one", "two")"),
        "without an instance, several simulators are named");
  result = client.call("list_instances");
  check(!result.error && result.text.contains(R"("instance":"one")") && result.text.contains(R"("instance":"two")"),
        "the running simulators are listed");
  check(!result.text.contains("stale"), "a directory without a simulator isn't listed");
  result = client.call("status", R"({"instance":"three"})");
  check(result.error && result.text == R"(No simulator named "three" is running. Running: "one", "two".)",
        "an unknown instance is refused, naming the running ones");

  result = client.call("status", R"({"instance":"one"})");
  const Json status = Json::parse(result.text);
  check(status.find("state")->as_string() == "playing", "a simulator whose flight controllers answer is playing");
  check(status.find("waiting_for") == nullptr, "nothing is waited for");
  check(status.find("vehicles")->as_array().at(0).find("controller")->as_bool(), "alpha has a flight controller");

  result = client.call("spawn_vehicle",
                       R"({"instance":"one","name":"bravo","north":1,"east":6,"altitude":2,"heading":-90,"rotors":6})");
  const std::string bravo_socket = (std::filesystem::absolute(root) / "one/vehicles/bravo.sock").native();
  check(!result.error && result.text.contains("heading 270") &&
            result.text.contains("Its SITL socket is " + bravo_socket + "\n"),
        "spawning says where the flight controller connects");
  result = client.call("status", R"({"instance":"one"})");
  check(result.text.contains(R"("state":"waiting","waiting_for":["bravo"])"),
        "a spawned vehicle holds the simulation");
  check(result.text.contains(
            R"({"name":"bravo","north":1,"east":6,"altitude":2,"heading":270,"rotors":6,"controller":false,)"
            R"("sitl_socket":")" + bravo_socket + R"("})"),
        "the status describes vehicles in friendly units, and where a flight controller connects");
  check(!result.text.contains("alpha.sock"), "a vehicle with a flight controller doesn't need its socket");
  result = client.call("spawn_vehicle", R"({"instance":"one","name":"bravo","north":0,"east":0})");
  check(result.error && result.text == R"(A vehicle named "bravo" exists already. Vehicles: "alpha", "bravo".)",
        "a taken name is refused, naming the vehicles");
  result = client.call("spawn_vehicle", R"({"instance":"one","name":"charlie","north":0,"east":0,"rotors":5})");
  check(result.error && result.text.contains("rotors must be even"), "an odd rotor count is refused");
  result = client.call("spawn_vehicle", R"({"instance":"one","name":"bad name","north":0,"east":0})");
  check(result.error && result.text.starts_with("Invalid name"), "an invalid name is refused");
  result = client.call("spawn_vehicle", R"({"instance":"one","name":"charlie","x":0,"y":0})");
  check(result.error && result.text.starts_with("Unknown argument x. Arguments: name, north"),
        "unknown arguments are refused, naming the right ones");
  result = client.call("remove_vehicle", R"({"instance":"one"})");
  check(result.error && result.text == "Missing argument name.", "missing arguments are named");
  result = client.call("spawn_vehicle", R"({"instance":"one","north":2})");
  check(!result.error && result.text.starts_with(R"(Spawned "drone0" at north 2, east 0)"),
        "a vehicle without a name is given one");
  check(!client.call("remove_vehicle", R"({"instance":"one","name":"drone0"})").error,
        "a vehicle is removed by the name it was given");
  result = client.call("spawn_vehicle", R"({"instance":"one","name":"charlie","north":"x","east":0})");
  check(result.error && result.text == "north must be a number.", "a number that isn't is refused");

  result = client.call("pause", R"({"instance":"one"})");
  check(!result.error && result.text.starts_with("Paused at"), "pausing");
  check(Json::parse(client.call("status", R"({"instance":"one"})").text).find("state")->as_string() == "paused",
        "a paused simulator says so");
  result = client.call("play", R"({"instance":"one"})");
  check(!result.error && result.text == "Playing.\nThe simulation waits until these vehicles have a flight "
                                        "controller: \"bravo\".",
        "playing says what the simulation waits for");
  result = client.call("reset", R"({"instance":"one"})");
  check(!result.error && result.text.starts_with("Reset."), "resetting");

  result = client.call("remove_vehicle", R"({"instance":"one","name":"charlie"})");
  check(result.error && result.text == R"(No vehicle named "charlie". Vehicles: "alpha", "bravo".)",
        "removing an unknown vehicle names the vehicles");
  result = client.call("remove_vehicle", R"({"instance":"one","name":"bravo"})");
  check(!result.error && result.text == R"(Removed vehicle "bravo".)", "removing a vehicle");
  check(Json::parse(client.call("status", R"({"instance":"one"})").text).find("state")->as_string() == "playing",
        "removing the vehicle waited for lets the simulation play");

  result = client.call("set_box", R"({"instance":"one","name":"wall","north":5,"east":"-1.5","length":0.3,)"
                                  R"("width":6,"height":3,"heading":10,"color":"Red"})");
  check(!result.error && result.text == R"(Added box: {"name":"wall","shape":"box","north":5,"east":-1.5,)"
                                        R"("altitude":0,"length":0.3,"width":6,"height":3,"heading":10,"color":"red"})",
        "adding a box, with a number as a string, says what it is");
  result = client.call("set_box", R"({"instance":"one","name":"wall","north":6,"east":0})");
  check(!result.error && result.text.starts_with(R"(Changed box: {"name":"wall","shape":"box","north":6,)"),
        "moving a box");
  result = client.call("set_box", R"({"instance":"one","name":"crate","north":1})");
  check(result.error && result.text == "length is needed for a new box.", "a new box needs its size");
  result = client.call("set_box", R"({"instance":"one","length":1,"width":1,"height":1})");
  check(!result.error && result.text.starts_with(R"(Added box: {"name":"box1",)"),
        "a box without a name is given one");
  result = client.call("set_box", R"({"instance":"one","name":"box1","width":3.3,"height":0.07})");
  check(!result.error && result.text.contains(R"("width":3.3,"height":0.07,)"),
        "sizes are given to the centimeter, without float noise");
  check(!client.call("remove_obstacle", R"({"instance":"one","name":"box1"})").error,
        "an obstacle is removed by the name it was given");
  result = client.call("set_box", R"({"instance":"one","name":"crate","north":-3,"length":0.5,"width":0.5,)"
                                  R"("height":0.5,"mass":2.5})");
  check(!result.error && result.text.ends_with(R"("color":"gray","mass":2.5})"), "adding a pushable box");
  result = client.call("set_box", R"({"instance":"one","name":"crate","mass":-1})");
  check(result.error && result.text == "mass can't be negative; 0 fixes it in place.", "a negative mass is refused");
  check(!client.call("remove_obstacle", R"({"instance":"one","name":"crate"})").error, "removing the pushable box");
  result = client.call("set_cylinder", R"({"instance":"one","name":"pole","north":3,"east":3,"diameter":0.4,)"
                                       R"("height":4,"altitude":1,"color":"#3366CC"})");
  check(!result.error && result.text.starts_with("Added cylinder"), "adding a cylinder");
  result = client.call("set_cylinder", R"({"instance":"one","name":"wall","diameter":1})");
  check(result.error && result.text == R"("wall" is a box, which set_cylinder can't change. Use set_box, another )"
                                       R"(name, or remove_obstacle first.)",
        "a box's name is refused for a cylinder");
  result = client.call("status", R"({"instance":"one"})");
  check(result.text.contains(R"({"name":"wall","shape":"box","north":6,"east":0,"altitude":0,"length":0.3,)"
                             R"("width":6,"height":3,"heading":10,"color":"red"})"),
        "a moved box keeps the size, heading and color it wasn't given");
  check(result.text.contains(R"({"name":"pole","shape":"cylinder","north":3,"east":3,"altitude":1,"diameter":0.4,)"
                             R"("height":4,"color":"#3366cc"})"),
        "a cylinder is described with its diameter, and its color as given");
  result = client.call("set_box", R"({"instance":"one","name":"b","north":0,"east":0,"length":0,"width":1,)"
                                  R"("height":1})");
  check(result.error && result.text == "length must be more than 0.", "an empty box is refused");
  result = client.call("set_cylinder", R"({"instance":"one","name":"c","north":0,"east":0,"diameter":1,)"
                                       R"("height":1,"color":"mauve"})");
  check(result.error && result.text.starts_with("Unknown color mauve. Use #rrggbb or one of: red,"),
        "an unknown color is refused, naming the known ones");
  result = client.call("set_box", R"({"instance":"one","name":"pole","length":1,"width":1,"height":1})");
  check(result.error && result.text.starts_with(R"("pole" is a cylinder, which set_box can't change.)"),
        "a cylinder's name is refused for a box, even given the whole size");
  result = client.call("remove_obstacle", R"({"instance":"one","name":"pole"})");
  check(!result.error && result.text == R"(Removed obstacle "pole".)", "removing an obstacle");
  result = client.call("remove_obstacle", R"({"instance":"one","name":"pole"})");
  check(result.error && result.text == R"(No obstacle named "pole". Obstacles: "wall".)",
        "removing an unknown obstacle names the obstacles");

  result = client.call("pause", R"({"instance":"two simulator"})");
  check(result.error && result.text == R"(No simulator named "two simulator" is running. Running: "one", "two".)",
        "instance names must match exactly");

  result = client.call("status", R"({"instance":"two","extra":null})");
  check(result.error && result.text.starts_with("Unknown argument extra"), "even null unknown arguments are refused");
  result = client.call("status", R"({"instance":null})");
  check(result.error && result.text.starts_with("Several simulators"), "a null argument counts as left out");
}

void test_one_simulator(sim::mcp::Server& server) {
  Client client{server};
  const Client::Result result = client.call("pause");
  check(!result.error, "with one simulator running, the instance can be left out");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::println(stderr, "usage: mcp-test <directory>");
    return EXIT_FAILURE;
  }
  const std::filesystem::path root = argv[1];
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root / "stale");  // As if left behind by a crash.

  test_json();
  {
    sim::mcp::Server server{sim::mcp::make_tools(sim::mcp::Simulators{root})};
    test_protocol(server);
  }
  const sim::mcp::Simulators simulators{root};
  sim::mcp::Server server{sim::mcp::make_tools(simulators)};
  {
    const TestSimulator one{root / "one"};
    {
      const TestSimulator two{root / "two"};
      test_tools(server, root);
    }
    test_one_simulator(server);
  }
  Client client{server};
  const Client::Result none = client.call("status");
  check(none.error && none.text == "No simulator is running.", "with no simulator running, that is said");

  if (failures == 0) {
    std::println("All MCP server checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
