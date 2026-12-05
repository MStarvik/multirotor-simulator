#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "assets/sha256.hpp"
#include "ipc/messages.hpp"
#include "ipc/snapshot_pool.hpp"
#include "ipc/unix_socket.hpp"
#include "runtime/flight_controller.hpp"
#include "runtime/sim_runner.hpp"

namespace sim::ipc {

// A viewer's connection to a simulator, over its simulator socket. Subscribes, and
// keeps a copy of what the simulator shows: its vehicles and their latest state,
// and everyone's drawings. The state comes from snapshots in shared memory, or over
// the socket from a simulator that can't give it a place for them. Never blocks:
// requests that don't fit in the socket are dropped, which only happens if the
// simulator falls far behind.
class SimClient {
 public:
  // Throws std::system_error if no simulator listens there.
  explicit SimClient(const std::filesystem::path& socket);

  [[nodiscard]] int fd() const { return fd_.get(); }

  // Asks for the state of the vehicles, which a later receive() picks up.
  void request_state();
  // Whether the state comes from snapshots in shared memory.
  [[nodiscard]] bool has_snapshots() const { return snapshots_.has_value(); }
  // Reads everything that arrived. Returns false once the simulator has gone away.
  [[nodiscard]] bool receive();

  // The latest state, with the vehicles it refers to. Without vehicles until the
  // first state arrives.
  [[nodiscard]] const runtime::Snapshot& snapshot() const { return snapshot_; }
  [[nodiscard]] const VizScene& drawings() const { return drawings_; }
  // Everything there is to see. Its assets are asked for as it arrives.
  [[nodiscard]] const std::shared_ptr<const SceneObjects>& objects() const { return objects_; }

  // Asks for an asset once; a later receive() picks it up.
  void request_asset(const assets::AssetId& id);
  // An asset's contents, once they have arrived. Empty for one the simulator didn't
  // have.
  [[nodiscard]] const std::vector<std::byte>* asset(const assets::AssetId& id) const;

  void set_paused(bool paused);
  void reset();
  void set_pilot_input(std::string_view vehicle, const runtime::PilotInput& input);

 private:
  void send(std::span<const std::byte> message);
  void handle_message(std::span<const std::byte> message, std::vector<UniqueFd>& fds);

  UniqueFd fd_;
  std::vector<std::byte> buffer_;
  std::shared_ptr<const runtime::Roster> roster_;  // The latest; the snapshot's may be older.
  std::shared_ptr<const runtime::Obstacles> obstacles_;
  std::shared_ptr<const SceneObjects> objects_;
  runtime::Snapshot snapshot_;
  VizScene drawings_;
  std::optional<SnapshotReader> snapshots_;
  std::map<assets::AssetId, std::vector<std::byte>> assets_;
  std::map<std::uint32_t, assets::AssetId> asset_requests_;  // Waiting for an answer, by request id.
  std::uint32_t next_request_id_ = 1;
};

}  // namespace sim::ipc
