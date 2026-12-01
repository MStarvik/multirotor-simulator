#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

#include "mcp/server.hpp"
#include "mcp/simulators.hpp"
#include "mcp/tools.hpp"
#include "runtime/options.hpp"

// An MCP server that lets a model control the simulators running on this machine:
// list them, play, pause and reset them, and add and remove vehicles and obstacles.
// Speaks MCP over stdin and stdout; logs to stderr.

namespace {

constexpr std::string_view usage = R"(Usage: {} [--socket-root DIR]

An MCP server (Model Context Protocol, over stdio) for controlling the simulators
running on this machine. Start it from an MCP client, such as:

  claude mcp add multirotor-sim -- {}

Options:
  --socket-root DIR   where to look for simulators, each in a directory named after
                      its instance (default: {})
)";

int run(std::span<char* const> args) {
  const std::filesystem::path default_root = sim::runtime::default_socket_directory("default").parent_path();
  std::filesystem::path root = default_root;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string_view option = args[i];
    if (option == "--help") {
      std::print(usage, args[0], args[0], default_root.native());
      return EXIT_SUCCESS;
    }
    if (option == "--socket-root" && i + 1 < args.size()) {
      root = args[++i];
    } else {
      throw std::invalid_argument{std::format("unknown option '{}' (see --help)", option)};
    }
  }

  const sim::mcp::Simulators simulators{root};
  sim::mcp::Server server{sim::mcp::make_tools(simulators)};
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.find_first_not_of(" \t\r") == std::string::npos) {
      continue;
    }
    if (const auto answer = server.handle(line)) {
      std::cout << *answer << '\n' << std::flush;
    }
  }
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
