#pragma once

// Snapshots of the state in shared memory, which subscribers ask for and lease (see
// "Snapshots of the state" in multirotor_sim/sim.h): the simulator's pool, and a
// subscriber's reader of it.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>

#include <multirotor_sim/sim.h>

#include "ipc/unix_socket.hpp"
#include "runtime/sim_runner.hpp"

namespace sim::ipc {

// How many subscribers can have snapshots at once. Each holds at most one buffer, so
// two more buffers than this means the simulator always has one free to write.
inline constexpr std::size_t max_snapshot_subscribers = 64;

// A shared memory mapping, unmapped when destroyed.
class Mapping {
 public:
  Mapping() = default;
  // Throws std::system_error if it can't be mapped.
  Mapping(int fd, std::size_t size, bool writable);
  ~Mapping();
  Mapping(Mapping&& other) noexcept;
  Mapping& operator=(Mapping&& other) noexcept;

  [[nodiscard]] std::byte* data() const { return data_; }
  [[nodiscard]] std::size_t size() const { return size_; }

 private:
  std::byte* data_ = nullptr;
  std::size_t size_ = 0;
};

// The simulator's side: writes a snapshot after a step when a subscriber has asked
// for one, into a buffer no subscriber holds.
class SnapshotPool {
 public:
  struct Subscription {
    std::size_t slot;  // Passed to unsubscribe().
    UniqueFd control;  // The subscriber's control region, to send it.
  };

  // Throws std::system_error if the shared memory can't be made.
  SnapshotPool();

  // The pool, to send subscribers. They can map it, but not write or resize it.
  [[nodiscard]] int pool_fd() const { return pool_fd_.get(); }
  [[nodiscard]] std::size_t pool_size() const { return pool_.size(); }
  [[nodiscard]] static std::size_t control_size();

  // Thread safe. Nothing if there are max_snapshot_subscribers already; throws
  // std::system_error if the control region can't be made.
  [[nodiscard]] std::optional<Subscription> subscribe();
  // Thread safe. Frees the buffer the subscriber held, if any.
  void unsubscribe(std::size_t slot);

  // From the simulation thread, with every snapshot it publishes.
  void publish(const runtime::Snapshot& snapshot);

  // How many snapshots have been written, for tests.
  [[nodiscard]] std::uint64_t written() const { return sequence_; }

 private:
  [[nodiscard]] sim_snapshot_pool& header() const;
  void write(std::uint32_t buffer, const runtime::Snapshot& snapshot);

  UniqueFd pool_fd_;
  Mapping pool_;
  std::uint32_t buffer_size_ = 0;
  std::uint32_t buffers_offset_ = 0;
  std::uint64_t sequence_ = 0;  // Only touched by the simulation thread.

  std::mutex mutex_;
  std::array<Mapping, max_snapshot_subscribers> controls_;  // Guarded by mutex_; empty when free.
};

// A subscriber's side.
class SnapshotReader {
 public:
  // Throws std::invalid_argument if the pool's layout doesn't fit its size, and
  // std::system_error if it can't be mapped.
  SnapshotReader(UniqueFd pool, std::size_t pool_size, UniqueFd control, std::size_t control_size);

  // Asks for a snapshot after the simulator's next step.
  void request();

  // Leases the latest snapshot, releasing the one held, if any. Null if there is
  // none yet. Valid until the next lease() or release().
  [[nodiscard]] const sim_snapshot* lease();
  void release();

  // The leased snapshot's vehicles and obstacles.
  [[nodiscard]] std::span<const sim_snapshot_vehicle> vehicles(const sim_snapshot& snapshot) const;
  [[nodiscard]] std::span<const sim_snapshot_obstacle> obstacles(const sim_snapshot& snapshot) const;

  // Leases the latest snapshot and copies it into `snapshot`, if it is of `roster`.
  // Returns false, leaving the vehicles alone, if there is none yet or it is of
  // another roster. Copies the obstacles' poses if they are of the snapshot's
  // obstacles, and otherwise leaves it without, but leaves its obstacles alone.
  [[nodiscard]] bool read_latest(const std::shared_ptr<const runtime::Roster>& roster, runtime::Snapshot& snapshot);

 private:
  [[nodiscard]] const sim_snapshot_pool& header() const;
  [[nodiscard]] sim_snapshot_control& control() const;

  Mapping pool_;
  Mapping control_;
  std::uint32_t buffer_count_ = 0;
  std::uint32_t buffer_size_ = 0;
  std::uint32_t buffers_offset_ = 0;
};

}  // namespace sim::ipc
