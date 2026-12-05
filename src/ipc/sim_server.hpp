#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <stop_token>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "ipc/asset_store.hpp"
#include "ipc/messages.hpp"
#include "ipc/scene_objects.hpp"
#include "ipc/snapshot_pool.hpp"
#include "ipc/unix_socket.hpp"
#include "runtime/sim_runner.hpp"
#include "runtime/triple_buffer.hpp"
#include "sim/multirotor.hpp"

namespace sim::ipc {

// Serves the simulator socket (see multirotor_sim/sim.h) on its own thread, so
// clients are never blocked by the simulation or a slow viewer. Keeps the drawings
// clients send, each client's own, until they remove them or disconnect. Turns
// requests into commands for the runner, and answers them once applied. Keeps
// subscribers up to date with the vehicles and drawings, and answers requests for
// the state of the vehicles.
class SimServer {
 public:
  // The runner and assets must outlive the server, and the runner not be running
  // yet. Clients add assets to, and fetch them from, `assets`.
  SimServer(std::filesystem::path socket_path, runtime::SimRunner& runner, AssetStore& assets);
  ~SimServer();

  SimServer(const SimServer&) = delete;
  SimServer& operator=(const SimServer&) = delete;

  // Cheap; compare with the scene's version to see if anything changed.
  [[nodiscard]] std::uint64_t drawings_version() const { return version_.load(std::memory_order_acquire); }
  [[nodiscard]] VizScene drawings() const;

 private:
  struct Client {
    UniqueFd fd;
    std::uint64_t id = 0;  // Numbered from 1 in the order clients connected.
    bool subscribed = false;
    // Subscribers only: the objects last sent, and the drawings that changed since
    // they were last sent.
    std::shared_ptr<const SceneObjects> sent_objects{};
    std::set<std::uint32_t> changed_drawings{};
    // Its place in the snapshot pool, if it has one, and its control region until
    // that has been sent.
    std::optional<std::size_t> snapshot_slot{};
    UniqueFd snapshot_control{};
    // Assets it asked for that didn't fit in its socket yet, with the request ids.
    std::vector<std::pair<std::uint32_t, assets::AssetId>> pending_assets{};
    bool blocked = false;  // Its socket was full; wait until it has room.
  };
  struct Reply;
  class ReplyQueue;

  void serve(const std::stop_token& stop);
  void receive(Client& client, std::span<std::byte> buffer);
  void handle_message(Client& client, std::span<const std::byte> message, std::vector<UniqueFd>& fds);
  void handle_drawing(const Client& client, std::span<const std::byte> message);
  void handle_request(Client& client, std::uint32_t type, std::span<const std::byte> message,
                      std::vector<UniqueFd>& fds);
  // Sends the assets a client asked for, while its socket has room.
  void send_assets(Client& client);
  // Applies the command, then answers the request if it asked for an answer.
  void submit(const Client& client, std::uint32_t request_id, runtime::Command command);
  void answer(const Client& client, std::uint32_t request_id, runtime::Status status, std::string_view message);
  void send_replies();
  // Sends a subscriber what changed since it was last sent, while its socket has room.
  void update(Client& client, const runtime::Snapshot& snapshot);
  // Returns false, and marks the client blocked, if its socket is full.
  [[nodiscard]] bool send_to(Client& client, std::span<const std::byte> message);
  void disconnect(Client& client);
  // Call with mutex_ held.
  void set_drawing(const Client& client, std::uint32_t client_drawing_id, VizDrawing drawing);
  void remove_drawing(const Client& client, std::uint32_t client_drawing_id);
  void remove_drawings_of(const Client& client);
  void changed(std::uint32_t drawing);

  ListeningSocket listener_;
  runtime::SimRunner& runner_;
  AssetStore& assets_;
  ObjectMaker objects_;  // Only used by the server's thread.
  runtime::TripleBuffer<runtime::Snapshot>& snapshots_;
  // Shared with the runner, which writes snapshots into it.
  std::shared_ptr<SnapshotPool> snapshot_pool_;
  // Shared with the runner's completions, which may outlive the server.
  std::shared_ptr<ReplyQueue> replies_;

  // Only touched by the server's thread.
  std::vector<Client> clients_;
  std::uint64_t next_client_id_ = 1;
  // Drawing ids as clients chose them, by client, to the ids subscribers know them by.
  std::map<std::pair<std::uint64_t, std::uint32_t>, std::uint32_t> drawing_ids_;
  std::uint32_t next_drawing_id_ = 1;

  mutable std::mutex mutex_;
  VizScene scene_;  // Guarded by mutex_.
  std::atomic<std::uint64_t> version_{0};
  std::jthread thread_;  // Last, so it stops before the members it uses are destroyed.
};

}  // namespace sim::ipc
