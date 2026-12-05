#pragma once

// Vehicle files: one concrete vehicle, in XML. See docs/files.md.

#include <filesystem>
#include <string>
#include <string_view>

#include <pugixml.hpp>

#include "files/xml.hpp"
#include "sim/multirotor.hpp"

namespace sim::files {

// Throws std::invalid_argument, saying where and what is wrong, for a file that
// isn't a valid vehicle.
[[nodiscard]] MultirotorModel parse_vehicle(std::string_view xml);
[[nodiscard]] MultirotorModel load_vehicle(const std::filesystem::path& path);

// A vehicle file that parse_vehicle reads back as the same model, apart from
// FrameGeometry, which files don't carry, and numbers rounded to 9 significant
// digits.
[[nodiscard]] std::string write_vehicle(const MultirotorModel& model);

// The whole file at `path`. Throws std::runtime_error if it can't be read.
[[nodiscard]] std::string read_file(const std::filesystem::path& path);

namespace detail {

// A vehicle from the child elements of `node`. The attributes of `node` are left to
// the caller.
[[nodiscard]] MultirotorModel read_vehicle(const xml::Document& document, pugi::xml_node node);

}  // namespace detail

}  // namespace sim::files
