#include "ipc/sim_client.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <cstdio>
#include <print>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <sys/socket.h>

namespace sim::ipc {

SimClient::SimClient(const std::filesystem::path& socket)
    : fd_{connect_to(socket)},
      buffer_(max_message_size),
      roster_{std::make_shared<const runtime::Roster>()},
      obstacles_{std::make_shared<const runtime::Obstacles>()},
      objects_{std::make_shared<const SceneObjects>()} {
  snapshot_.roster = roster_;
  snapshot_.obstacles = obstacles_;
  send(to_bytes(make_header(SIM_CTL_SUBSCRIBE)));
}

void SimClient::request_state() {
  if (snapshots_) {
    snapshots_->request();
  } else {
    send(to_bytes(make_header(SIM_CTL_GET_STATE)));
  }
}

void SimClient::request_asset(const assets::AssetId& id) {
  if (assets_.contains(id) || std::ranges::any_of(asset_requests_, [&](const auto& r) { return r.second == id; })) {
    return;
  }
  const std::uint32_t request_id = next_request_id_++;
  sim_ctl_get_asset request{.header = make_header(SIM_CTL_GET_ASSET, request_id), .asset = {}};
  std::memcpy(request.asset, id.data(), id.size());
  asset_requests_.emplace(request_id, id);
  send(to_bytes(request));
}

const std::vector<std::byte>* SimClient::asset(const assets::AssetId& id) const {
  const auto found = assets_.find(id);
  return found != assets_.end() ? &found->second : nullptr;
}

void SimClient::set_paused(bool paused) {
  send(to_bytes(sim_ctl_pause{.header = make_header(SIM_CTL_PAUSE), .paused = paused, .reserved = 0}));
}

void SimClient::reset() { send(to_bytes(make_header(SIM_CTL_RESET))); }

void SimClient::set_pilot_input(std::string_view vehicle, const runtime::PilotInput& input) {
  sim_ctl_pilot_input request{
      .header = make_header(SIM_CTL_PILOT_INPUT),
      .vehicle = {},
      .sticks = {input.roll, input.pitch, input.yaw, input.throttle},
  };
  write_name(vehicle, request.vehicle);
  send(to_bytes(request));
}

void SimClient::send(std::span<const std::byte> message) {
  // A full socket drops the request; a closed one shows in receive().
  ::send(fd_.get(), message.data(), message.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
}

bool SimClient::receive() {
  std::vector<UniqueFd> fds;
  while (true) {
    const ssize_t length = receive_with_fds(fd_.get(), buffer_, fds);
    if (length < 0 && errno == EINTR) {
      continue;
    }
    if (length < 0 && errno == EAGAIN) {
      // A snapshot for vehicles that are already gone again is skipped.
      if (snapshots_) {
        [[maybe_unused]] const bool current = snapshots_->read_latest(roster_, snapshot_);
      }
      return true;
    }
    if (length <= 0) {
      return false;
    }
    if (static_cast<std::size_t>(length) > buffer_.size()) {
      std::println(stderr, "warning: dropped a {} byte message from the simulator, larger than the maximum", length);
      continue;
    }
    try {
      handle_message(std::span{buffer_}.first(static_cast<std::size_t>(length)), fds);
    } catch (const std::invalid_argument& error) {
      std::println(stderr, "warning: dropped {} from the simulator", error.what());
    }
  }
}

void SimClient::handle_message(std::span<const std::byte> message, std::vector<UniqueFd>& fds) {
  if (message.size() < sizeof(sim_header)) {
    throw std::invalid_argument{"a message too short for a header"};
  }
  const auto header = read_as<sim_header>(message);
  if (header.version != SIM_PROTOCOL_VERSION) {
    throw std::invalid_argument{"a message of another protocol version"};
  }
  switch (header.type) {
    case SIM_VIEW_OBJECTS: {
      objects_ = decode_objects(message);
      // The vehicles and obstacles, by name, for matching states and snapshots to.
      auto roster = std::make_shared<runtime::Roster>();
      auto obstacles = std::make_shared<runtime::Obstacles>();
      roster->version = objects_->roster_version;
      obstacles->version = objects_->obstacles_version;
      for (const SceneObject& object : objects_->objects) {
        if (object.kind == ObjectKind::vehicle) {
          roster->vehicles.push_back({.name = object.name, .model = {}, .initial_state = {}});
        } else if (object.kind == ObjectKind::obstacle) {
          runtime::Obstacle obstacle;
          obstacle.name = object.name;
          obstacles->obstacles.push_back(std::move(obstacle));
        }
        request_asset(object.visual.asset);
      }
      roster_ = std::move(roster);
      obstacles_ = std::move(obstacles);
      // Obstacles don't move with the vehicles, so they needn't wait for a state.
      snapshot_.obstacles = obstacles_;
      break;
    }
    case SIM_VIEW_STATE: {
      // States for vehicles that are already gone again are skipped.
      [[maybe_unused]] const bool current = decode_state(message, roster_, snapshot_);
      break;
    }
    case SIM_VIEW_SNAPSHOTS: {
      if (message.size() != sizeof(sim_view_snapshots) || fds.size() != 2) {
        throw std::invalid_argument{"a snapshot message without its pool and control region"};
      }
      const auto sizes = read_as<sim_view_snapshots>(message);
      try {
        snapshots_.emplace(std::move(fds[0]), static_cast<std::size_t>(sizes.pool_size), std::move(fds[1]),
                           static_cast<std::size_t>(sizes.control_size));
      } catch (const std::system_error& error) {
        // Asks for the state over the socket instead.
        std::println(stderr, "warning: could not map the simulator's snapshots: {}", error.what());
      }
      break;
    }
    case SIM_VIEW_ASSET: {
      if (message.size() != sizeof(sim_view_asset) || fds.size() != 1) {
        throw std::invalid_argument{"an asset message without its memfd"};
      }
      const auto answer = read_as<sim_view_asset>(message);
      const auto request = asset_requests_.find(header.id);
      if (request == asset_requests_.end() || answer.size > SIM_MAX_ASSET_SIZE ||
          std::memcmp(answer.asset, request->second.data(), request->second.size()) != 0) {
        throw std::invalid_argument{"an asset that wasn't asked for"};
      }
      std::vector<std::byte> contents;
      if (answer.size > 0) {
        const Mapping mapping{fds.front().get(), static_cast<std::size_t>(answer.size), false};
        contents.assign(mapping.data(), mapping.data() + mapping.size());
      }
      assets_.emplace(request->second, std::move(contents));
      asset_requests_.erase(request);
      break;
    }
    case SIM_CTL_REPLY: {
      // A refused request for an asset leaves it empty, rather than waited for.
      const auto request = asset_requests_.find(header.id);
      if (request != asset_requests_.end() && message.size() == sizeof(sim_ctl_reply)) {
        assets_.emplace(request->second, std::vector<std::byte>{});
        asset_requests_.erase(request);
      }
      break;
    }
    case SIM_VIZ_MARKER:
    case SIM_VIZ_PATH:
      drawings_.drawings[header.id] = decode_drawing(message);
      ++drawings_.version;
      break;
    case SIM_VIZ_REMOVE:
      drawings_.drawings.erase(header.id);
      ++drawings_.version;
      break;
    default:
      break;  // Replies to requests, which a viewer doesn't need.
  }
}

}  // namespace sim::ipc
