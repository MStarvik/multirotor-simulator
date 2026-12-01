#include "mcp/server.hpp"

#include <algorithm>
#include <array>
#include <exception>
#include <format>
#include <stdexcept>
#include <utility>

namespace sim::mcp {
namespace {

// Newest first; a client asking for another is offered the newest.
constexpr std::array supported_versions{"2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"};

// JSON-RPC error codes.
constexpr int parse_error = -32700;
constexpr int invalid_request = -32600;
constexpr int method_not_found = -32601;
constexpr int invalid_params = -32602;
constexpr int internal_error = -32603;

// An error to answer a request with.
class RpcError : public std::runtime_error {
 public:
  RpcError(int code, const std::string& message) : std::runtime_error{message}, code_{code} {}
  [[nodiscard]] int code() const { return code_; }

 private:
  int code_;
};

std::string response(const Json& id, Json result) {
  return Json{Json::Object{{"jsonrpc", "2.0"}, {"id", id}, {"result", std::move(result)}}}.dump();
}

std::string error_response(const Json& id, int code, std::string_view message) {
  return Json{Json::Object{
                  {"jsonrpc", "2.0"},
                  {"id", id},
                  {"error", Json::Object{{"code", code}, {"message", message}}},
              }}
      .dump();
}

Json text_result(std::string_view text, bool error) {
  return Json::Object{
      {"content", Json::Array{Json::Object{{"type", "text"}, {"text", text}}}},
      {"isError", error},
  };
}

}  // namespace

std::optional<std::string> Server::handle(std::string_view line) {
  Json message;
  try {
    message = Json::parse(line);
  } catch (const std::invalid_argument& error) {
    return error_response(nullptr, parse_error, error.what());
  }
  const Json* id = message.find("id");
  const Json* method = message.find("method");
  if (method == nullptr || !method->is_string()) {
    // A response to a request of ours, which we never send, or garbage.
    return id != nullptr && message.find("result") == nullptr && message.find("error") == nullptr
               ? std::optional{error_response(*id, invalid_request, "not a request")}
               : std::nullopt;
  }
  if (id == nullptr) {
    return std::nullopt;  // A notification, such as notifications/initialized: nothing to do.
  }

  const Json* params = message.find("params");
  const Json no_params = Json::Object{};
  try {
    const std::string& name = method->as_string();
    if (name == "initialize") {
      return response(*id, initialize(params != nullptr ? *params : no_params));
    }
    if (name == "ping") {
      return response(*id, Json::Object{});
    }
    if (name == "tools/list") {
      return response(*id, list_tools());
    }
    if (name == "tools/call") {
      return response(*id, call_tool(params != nullptr ? *params : no_params));
    }
    return error_response(*id, method_not_found, std::format("unknown method {}", name));
  } catch (const RpcError& error) {
    return error_response(*id, error.code(), error.what());
  } catch (const std::exception& error) {
    return error_response(*id, internal_error, error.what());
  }
}

Json Server::initialize(const Json& params) const {
  std::string version = supported_versions.front();
  if (const Json* requested = params.find("protocolVersion"); requested != nullptr && requested->is_string()) {
    if (std::ranges::contains(supported_versions, requested->as_string())) {
      version = requested->as_string();
    }
  }
  return Json::Object{
      {"protocolVersion", version},
      {"capabilities", Json::Object{{"tools", Json::Object{}}}},
      {"serverInfo", Json::Object{{"name", "multirotor-sim"}, {"version", "0.1.0"}}},
      {"instructions", instructions},
  };
}

Json Server::list_tools() const {
  Json::Array tools;
  for (const Tool& tool : tools_) {
    tools.push_back(Json::Object{
        {"name", tool.name},
        {"description", tool.description},
        {"inputSchema", tool.input_schema},
    });
  }
  return Json::Object{{"tools", std::move(tools)}};
}

Json Server::call_tool(const Json& params) const {
  const Json* name = params.find("name");
  if (name == nullptr || !name->is_string()) {
    throw RpcError{invalid_params, "tools/call needs the name of a tool"};
  }
  const auto tool = std::ranges::find(tools_, name->as_string(), &Tool::name);
  if (tool == tools_.end()) {
    throw RpcError{invalid_params, std::format("unknown tool {}", name->as_string())};
  }
  const Json* arguments = params.find("arguments");
  try {
    return text_result(tool->call(arguments != nullptr ? *arguments : Json{}), false);
  } catch (const ToolError& error) {
    return text_result(error.what(), true);
  }
}

}  // namespace sim::mcp
