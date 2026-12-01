#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "mcp/json.hpp"
#include "mcp/tools.hpp"

namespace sim::mcp {

// The Model Context Protocol over stdio: JSON-RPC 2.0, one message per line. Serves
// tools, nothing else.
class Server {
 public:
  explicit Server(std::vector<Tool> tools) : tools_{std::move(tools)} {}

  // Handles one line from the client. Returns the line to answer with, if any;
  // notifications aren't answered.
  [[nodiscard]] std::optional<std::string> handle(std::string_view line);

 private:
  [[nodiscard]] Json initialize(const Json& params) const;
  [[nodiscard]] Json list_tools() const;
  [[nodiscard]] Json call_tool(const Json& params) const;

  std::vector<Tool> tools_;
};

}  // namespace sim::mcp
