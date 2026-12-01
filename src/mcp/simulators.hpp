#pragma once

#include <cstdint>
#include <filesystem>
#include <format>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <multirotor_sim/sim.h>

#include "ipc/messages.hpp"
#include "ipc/unix_socket.hpp"

namespace sim::mcp {

// A failure to tell the model about, in words it can act on.
class ToolError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// A connection to one simulator's simulator socket.
class Simulator {
 public:
  Simulator(std::string instance, ipc::UniqueFd fd) : instance_{std::move(instance)}, fd_{std::move(fd)} {}

  [[nodiscard]] const std::string& instance() const { return instance_; }

  // Throws ToolError if the simulator doesn't answer.
  [[nodiscard]] ipc::Scene scene();
  // Sends a request and returns the reply. Throws ToolError if the simulator
  // doesn't answer.
  [[nodiscard]] sim_ctl_reply request(std::span<const std::byte> message);

 private:
  // The answer to a request just sent with this id.
  [[nodiscard]] std::vector<std::byte> receive(std::uint32_t id);
  [[nodiscard]] std::uint32_t send(std::span<const std::byte> message);

  std::string instance_;
  ipc::UniqueFd fd_;
  std::uint32_t next_id_ = 1;
};

// The simulators running under a socket root, each in a directory named after its
// instance (see runtime::default_socket_directory).
class Simulators {
 public:
  explicit Simulators(const std::filesystem::path& root) : root_{std::filesystem::absolute(root)} {}

  [[nodiscard]] const std::filesystem::path& root() const { return root_; }

  // Where a flight controller connects to a vehicle, over SITL.
  [[nodiscard]] std::filesystem::path vehicle_socket(std::string_view instance, std::string_view vehicle) const {
    return root_ / instance / "vehicles" / std::format("{}.sock", vehicle);
  }

  // The instances running, sorted by name. A directory whose socket doesn't accept
  // a connection, as one left behind by a crash, doesn't count.
  [[nodiscard]] std::vector<std::string> running() const;

  // Connects to the named instance, or without a name to the only one running.
  // Throws ToolError if there is no such simulator, or without a name, if there
  // isn't exactly one.
  [[nodiscard]] Simulator connect(std::optional<std::string_view> instance) const;

 private:
  [[nodiscard]] std::optional<ipc::UniqueFd> try_connect(std::string_view instance) const;

  std::filesystem::path root_;
};

}  // namespace sim::mcp
