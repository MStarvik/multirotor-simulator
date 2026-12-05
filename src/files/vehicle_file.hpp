#pragma once

// Vehicle files: one concrete vehicle, in XML. See docs/files.md.

#include <cstddef>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <pugixml.hpp>

#include "files/xml.hpp"
#include "runtime/sim_runner.hpp"
#include "sim/multirotor.hpp"

namespace sim::files {

struct Vehicle {
  MultirotorModel model;
  std::optional<runtime::Visual> visual;
  // The contents of the .glb files it names, by their asset names, to add as assets.
  std::map<assets::AssetId, std::vector<std::byte>> assets;
};

// Throw std::invalid_argument, saying where and what is wrong, for a file that
// isn't a valid vehicle, and std::runtime_error for a .glb that can't be read. A
// vehicle given as text can only name its visual by an asset name ("sha256:…");
// one loaded from a file can also name a .glb file, relative to it.
[[nodiscard]] Vehicle parse_vehicle(std::string_view xml);
[[nodiscard]] Vehicle load_vehicle(const std::filesystem::path& path);

// A vehicle file that parse_vehicle reads back as the same model, apart from
// FrameGeometry, which files don't carry, and numbers rounded to 9 significant
// digits. Its visual names its asset by `asset_file` if given, and otherwise by
// the asset's name.
[[nodiscard]] std::string write_vehicle(const MultirotorModel& model,
                                        const std::optional<runtime::Visual>& visual = {},
                                        std::string_view asset_file = {});

// The whole file at `path`. Throws std::runtime_error if it can't be read.
[[nodiscard]] std::string read_file(const std::filesystem::path& path);

namespace detail {

// A vehicle from the child elements of `node`. The attributes of `node` are left to
// the caller. A visual's .glb file is found relative to `directory`, or refused
// without one.
[[nodiscard]] Vehicle read_vehicle(const xml::Document& document, pugi::xml_node node,
                                   const std::filesystem::path* directory);

}  // namespace detail

}  // namespace sim::files
