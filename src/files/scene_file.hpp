#pragma once

// Scene files: the vehicles and obstacles a simulation starts with, in XML. See
// docs/files.md.

#include <filesystem>
#include <string_view>
#include <vector>

#include "runtime/sim_runner.hpp"

namespace sim::files {

struct SceneFile {
  std::vector<runtime::VehicleSpec> vehicles;
  std::vector<runtime::Obstacle> obstacles;
};

// Throws std::invalid_argument, saying where and what is wrong, for a file that
// isn't a valid scene, or std::runtime_error for a vehicle file that can't be read.
// Vehicle files are found relative to `directory`.
[[nodiscard]] SceneFile parse_scene(std::string_view xml, const std::filesystem::path& directory);
[[nodiscard]] SceneFile load_scene(const std::filesystem::path& path);

}  // namespace sim::files
