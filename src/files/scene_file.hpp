#pragma once

// Scene files: the vehicles, obstacles and terrain a simulation starts with, in
// XML. See docs/files.md.

#include <cstddef>
#include <filesystem>
#include <map>
#include <optional>
#include <string_view>
#include <vector>

#include "runtime/sim_runner.hpp"

namespace sim::files {

struct SceneFile {
  std::vector<runtime::VehicleSpec> vehicles;
  std::vector<runtime::Obstacle> obstacles;
  std::optional<runtime::Terrain> terrain;
  // The contents of the .glb files its vehicles name, by their asset names, to add
  // as assets.
  std::map<assets::AssetId, std::vector<std::byte>> assets;
};

// Throws std::invalid_argument, saying where and what is wrong, for a file that
// isn't a valid scene, or std::runtime_error for a vehicle file that can't be read.
// Vehicle and height files are found relative to `directory`.
[[nodiscard]] SceneFile parse_scene(std::string_view xml, const std::filesystem::path& directory);
[[nodiscard]] SceneFile load_scene(const std::filesystem::path& path);

// A height file: heights in meters, separated by spaces, one row of the grid per
// line, north to south. Blank lines and lines starting with # are skipped. Fills
// in the grid's rows, columns and heights; throws std::invalid_argument, naming
// the line, for anything else or rows of different lengths.
void parse_heights(std::string_view text, TerrainGeometry& terrain);

}  // namespace sim::files
