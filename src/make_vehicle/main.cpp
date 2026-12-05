#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "assets/glb.hpp"
#include "assets/sha256.hpp"
#include "assets/shapes.hpp"
#include "files/vehicle_file.hpp"
#include "sim/multirotor.hpp"

// Writes a vehicle file for a symmetric frame: identical rotors evenly spaced on a
// circle, alternating spin direction. The shorthand for vehicles that don't need a
// file written by hand. With --output, also writes its visual mesh next to it, as a
// .glb to start from in a 3D modelling tool.

namespace {

constexpr std::string_view usage = R"(Usage: {} [options]

Writes a vehicle file for a symmetric multirotor frame.

  --rotors N        number of rotors; even, 4 to 12 (default: 4)
  --arm-length M    distance from the center to each rotor in meters (default: 0.225)
  --mass KG         mass in kilograms (default: 1.0)
  --output FILE     write to FILE instead of standard output, and the vehicle's
                    visual mesh next to it, with the extension .glb
  --help            show this help
)";

template <typename T>
T parse_number(std::string_view option, std::string_view text) {
  T value{};
  const char* const end = text.data() + text.size();
  const auto [parsed_end, error] = std::from_chars(text.data(), end, value);
  if (error != std::errc{} || parsed_end != end) {
    throw std::invalid_argument{std::format("invalid value for {}: '{}'", option, text)};
  }
  return value;
}

void write(const std::filesystem::path& path, std::span<const std::byte> contents) {
  std::ofstream file{path, std::ios::binary};
  file.write(reinterpret_cast<const char*>(contents.data()), static_cast<std::streamsize>(contents.size()));
  file.close();
  if (!file) {
    throw std::runtime_error{std::format("could not write {}", path.native())};
  }
}

int run(std::span<char* const> args) {
  sim::SymmetricFrame frame;
  std::string output;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string_view option = args[i];
    const auto value = [&] {
      if (i + 1 >= args.size()) {
        throw std::invalid_argument{std::format("{} needs a value", option)};
      }
      return std::string_view{args[++i]};
    };
    if (option == "--help") {
      std::print(usage, args.front());
      return EXIT_SUCCESS;
    } else if (option == "--rotors") {
      frame.rotor_count = parse_number<int>(option, value());
    } else if (option == "--arm-length") {
      frame.arm_length = parse_number<double>(option, value());
    } else if (option == "--mass") {
      frame.body.mass = parse_number<double>(option, value());
    } else if (option == "--output") {
      output = value();
    } else {
      throw std::invalid_argument{std::format("unknown option '{}' (see --help)", option)};
    }
  }

  const sim::MultirotorModel model = sim::make_multirotor(frame);
  if (output.empty()) {
    // Without a mesh of its own, the simulator draws it the same way.
    std::print("{}", sim::files::write_vehicle(model));
    return EXIT_SUCCESS;
  }
  const std::filesystem::path path = output;
  std::filesystem::path mesh_path = path;
  mesh_path.replace_extension(".glb");
  const std::vector<std::byte> mesh = sim::assets::write_glb(sim::assets::make_multirotor_mesh(model));
  const sim::runtime::Visual visual{.asset = sim::assets::sha256(mesh)};
  write(mesh_path, std::as_bytes(std::span{mesh}));
  const std::string vehicle = sim::files::write_vehicle(model, visual, mesh_path.filename().native());
  write(path, std::as_bytes(std::span{vehicle}));
  return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run({argv, static_cast<std::size_t>(argc)});
  } catch (const std::exception& error) {
    std::println(stderr, "error: {}", error.what());
    return EXIT_FAILURE;
  }
}
