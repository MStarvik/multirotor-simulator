#pragma once

#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "mcp/json.hpp"
#include "mcp/simulators.hpp"

// The MCP server's tools, for models down to a few billion parameters: flat
// arguments in friendly units (north, east, altitude up; degrees), results that say
// what is now true, and errors that say what to do instead.

namespace sim::mcp {

// What every model reading the tools should know, sent as the server's instructions.
inline constexpr std::string_view instructions =
    "Controls running multirotor simulators. Positions are meters north, east and altitude above ground. "
    "Headings are degrees clockwise from north. instance can be left out when only one simulator runs. "
    "The simulation only advances while every vehicle has a flight controller connected. "
    "These tools can't fly vehicles; their flight controllers do. "
    "Look up names, positions and SITL sockets with status rather than asking the user.";

struct Tool {
  std::string name;
  std::string description;
  Json input_schema;
  // Returns the text for the model. Throws ToolError for a failure to report to it.
  std::function<std::string(const Json& arguments)> call;
};

[[nodiscard]] std::vector<Tool> make_tools(const Simulators& simulators);  // Kept as a copy.

}  // namespace sim::mcp
