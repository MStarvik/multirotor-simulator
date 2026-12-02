#include "mcp/simulators.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <exception>
#include <format>

#include <poll.h>
#include <sys/socket.h>

#include "runtime/sim_runner.hpp"

namespace sim::mcp {
namespace {

// Requests are answered between simulation steps, which take far less than this,
// even waiting for a flight controller.
constexpr auto answer_timeout = std::chrono::seconds{5};

// Names in prose are quoted, so that a vehicle named 0 doesn't read as a count.
std::string in_quotes(std::string_view name) { return std::format("\"{}\"", name); }

std::string join_quoted(const std::vector<std::string>& names) {
  std::string joined;
  for (const std::string& name : names) {
    joined += (joined.empty() ? "" : ", ") + in_quotes(name);
  }
  return joined;
}

}  // namespace

ipc::Scene Simulator::scene() {
  const std::uint32_t id = send(ipc::to_bytes(ipc::make_header(SIM_CTL_GET_SCENE)));
  const std::vector<std::byte> answer = receive(id);
  if (ipc::read_as<sim_header>(answer).type != SIM_VIEW_SCENE) {
    throw ToolError{std::format("Simulator \"{}\" sent an unexpected answer.", instance_)};
  }
  try {
    return ipc::decode_scene(answer);
  } catch (const std::invalid_argument&) {
    throw ToolError{std::format("Simulator \"{}\" sent a malformed answer.", instance_)};
  }
}

sim_ctl_reply Simulator::request(std::span<const std::byte> message) {
  const std::uint32_t id = send(message);
  const std::vector<std::byte> answer = receive(id);
  if (answer.size() != sizeof(sim_ctl_reply) || ipc::read_as<sim_header>(answer).type != SIM_CTL_REPLY) {
    throw ToolError{std::format("Simulator \"{}\" sent an unexpected answer.", instance_)};
  }
  sim_ctl_reply reply = ipc::read_as<sim_ctl_reply>(answer);
  reply.message[sizeof reply.message - 1] = '\0';
  return reply;
}

std::uint32_t Simulator::send(std::span<const std::byte> message) {
  std::vector<std::byte> bytes{message.begin(), message.end()};
  sim_header header = ipc::read_as<sim_header>(bytes);
  header.id = next_id_++;
  std::memcpy(bytes.data(), &header, sizeof header);
  if (::send(fd_.get(), bytes.data(), bytes.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(bytes.size())) {
    throw ToolError{std::format("Simulator \"{}\" has stopped.", instance_)};
  }
  return header.id;
}

std::vector<std::byte> Simulator::receive(std::uint32_t id) {
  const auto deadline = std::chrono::steady_clock::now() + answer_timeout;
  std::vector<std::byte> buffer(ipc::max_message_size);
  while (true) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
    if (left.count() <= 0 || ipc::wait_readable(fd_.get(), static_cast<int>(left.count())) == 0) {
      throw ToolError{std::format("Simulator \"{}\" didn't answer.", instance_)};
    }
    const ssize_t length = ::recv(fd_.get(), buffer.data(), buffer.size(), MSG_DONTWAIT);
    if (length == 0 || (length < 0 && errno != EAGAIN && errno != EINTR)) {
      throw ToolError{std::format("Simulator \"{}\" has stopped.", instance_)};
    }
    if (length < static_cast<ssize_t>(sizeof(sim_header))) {
      continue;
    }
    buffer.resize(static_cast<std::size_t>(length));
    if (ipc::read_as<sim_header>(buffer).id == id) {
      return buffer;
    }
    buffer.resize(ipc::max_message_size);  // An answer to an earlier request that timed out.
  }
}

std::vector<std::string> Simulators::running() const {
  std::vector<std::string> instances;
  std::error_code error;
  for (const auto& entry : std::filesystem::directory_iterator{root_, error}) {
    const std::string name = entry.path().filename().string();
    if (runtime::is_valid_name(name) && try_connect(name)) {
      instances.push_back(name);
    }
  }
  std::ranges::sort(instances);
  return instances;
}

Simulator Simulators::connect(std::optional<std::string_view> instance) const {
  if (instance) {
    if (runtime::is_valid_name(*instance)) {
      if (std::optional<ipc::UniqueFd> fd = try_connect(*instance)) {
        return {std::string{*instance}, std::move(*fd)};
      }
    }
    const std::vector<std::string> instances = running();
    throw ToolError{instances.empty()
                        ? std::format("No simulator named {} is running, nor any other.", in_quotes(*instance))
                        : std::format("No simulator named {} is running. Running: {}.", in_quotes(*instance), join_quoted(instances))};
  }

  const std::vector<std::string> instances = running();
  if (instances.empty()) {
    throw ToolError{"No simulator is running."};
  }
  if (instances.size() > 1) {
    throw ToolError{std::format("Several simulators are running: {}. Call again with instance set to one of them.",
                                join_quoted(instances))};
  }
  std::optional<ipc::UniqueFd> fd = try_connect(instances.front());
  if (!fd) {
    throw ToolError{std::format("Simulator \"{}\" has stopped.", instances.front())};
  }
  return {instances.front(), std::move(*fd)};
}

std::optional<ipc::UniqueFd> Simulators::try_connect(std::string_view instance) const {
  try {
    return ipc::connect_to(root_ / instance / "sim.sock");
  } catch (const std::exception&) {  // Not running, or a path too long to be a socket.
    return std::nullopt;
  }
}

}  // namespace sim::mcp
