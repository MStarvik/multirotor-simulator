#include "ipc/snapshot_pool.hpp"

#include <algorithm>
#include <atomic>
#include <bitset>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace sim::ipc {
namespace {

static_assert(runtime::max_vehicles == SIM_MAX_VEHICLES);
static_assert(runtime::max_obstacles == SIM_MAX_OBSTACLES);

constexpr std::size_t buffer_count = max_snapshot_subscribers + 2;
constexpr std::size_t alignment = 64;  // Of the buffers, so none shares a cache line.
constexpr std::size_t page_size = 4096;

constexpr std::size_t round_up(std::size_t size, std::size_t to) { return (size + to - 1) / to * to; }

[[noreturn]] void throw_errno(const char* what) { throw std::system_error{errno, std::generic_category(), what}; }

UniqueFd make_shared_memory(const char* name, std::size_t size) {
  UniqueFd fd{::memfd_create(name, MFD_CLOEXEC | MFD_ALLOW_SEALING)};
  if (!fd) {
    throw_errno("memfd_create");
  }
  if (::ftruncate(fd.get(), static_cast<off_t>(size)) != 0) {
    throw_errno("ftruncate");
  }
  return fd;
}

// So that the other process can't resize it, and with `writable` false, can't map it
// writable either.
void seal(int fd, bool writable) {
  // A process that shrank it would make the other one crash on touching it.
  const int seals = F_SEAL_SHRINK | F_SEAL_GROW | (writable ? 0 : F_SEAL_FUTURE_WRITE);
  if (::fcntl(fd, F_ADD_SEALS, seals) != 0) {
    throw_errno("sealing shared memory");
  }
}

std::atomic_ref<std::uint32_t> atomic(std::uint32_t& value) { return std::atomic_ref<std::uint32_t>{value}; }

void copy(const Vec3& from, double (&to)[3]) {
  to[0] = from.x;
  to[1] = from.y;
  to[2] = from.z;
}

void copy(const Quat& from, double (&to)[4]) {
  to[0] = from.w;
  to[1] = from.x;
  to[2] = from.y;
  to[3] = from.z;
}

}  // namespace

Mapping::Mapping(int fd, std::size_t size, bool writable) : size_{size} {
  void* data = ::mmap(nullptr, size, writable ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, 0);
  if (data == MAP_FAILED) {
    throw_errno("mmap");
  }
  data_ = static_cast<std::byte*>(data);
}

Mapping::~Mapping() {
  if (data_ != nullptr) {
    ::munmap(data_, size_);
  }
}

Mapping::Mapping(Mapping&& other) noexcept
    : data_{std::exchange(other.data_, nullptr)}, size_{std::exchange(other.size_, 0)} {}

Mapping& Mapping::operator=(Mapping&& other) noexcept {
  if (this != &other) {
    if (data_ != nullptr) {
      ::munmap(data_, size_);
    }
    data_ = std::exchange(other.data_, nullptr);
    size_ = std::exchange(other.size_, 0);
  }
  return *this;
}

SnapshotPool::SnapshotPool()
    : buffer_size_{static_cast<std::uint32_t>(round_up(sizeof(sim_snapshot) +
                                                           SIM_MAX_VEHICLES * sizeof(sim_snapshot_vehicle) +
                                                           SIM_MAX_OBSTACLES * sizeof(sim_snapshot_obstacle),
                                                       alignment))},
      buffers_offset_{static_cast<std::uint32_t>(round_up(sizeof(sim_snapshot_pool), alignment))} {
  const std::size_t size = round_up(buffers_offset_ + buffer_count * buffer_size_, page_size);
  pool_fd_ = make_shared_memory("multirotor-sim-snapshots", size);
  pool_ = Mapping{pool_fd_.get(), size, true};
  seal(pool_fd_.get(), false);
  header() = {
      .buffer_count = static_cast<std::uint32_t>(buffer_count),
      .buffer_size = buffer_size_,
      .buffers_offset = buffers_offset_,
      .latest = SIM_SNAPSHOT_NONE,
  };
}

sim_snapshot_pool& SnapshotPool::header() const { return *reinterpret_cast<sim_snapshot_pool*>(pool_.data()); }

std::size_t SnapshotPool::control_size() { return page_size; }

std::optional<SnapshotPool::Subscription> SnapshotPool::subscribe() {
  const std::lock_guard lock{mutex_};
  const auto free = std::ranges::find_if(controls_, [](const Mapping& control) { return control.data() == nullptr; });
  if (free == controls_.end()) {
    return std::nullopt;
  }
  UniqueFd fd = make_shared_memory("multirotor-sim-snapshot-control", control_size());
  Mapping control{fd.get(), control_size(), true};
  seal(fd.get(), true);
  *reinterpret_cast<sim_snapshot_control*>(control.data()) = {.lease = SIM_SNAPSHOT_NONE, .request = 0};
  *free = std::move(control);
  return Subscription{.slot = static_cast<std::size_t>(free - controls_.begin()), .control = std::move(fd)};
}

void SnapshotPool::unsubscribe(std::size_t slot) {
  const std::lock_guard lock{mutex_};
  if (slot < controls_.size()) {
    controls_[slot] = Mapping{};
  }
}

void SnapshotPool::publish(const runtime::Snapshot& snapshot) {
  const std::lock_guard lock{mutex_};
  // Taking each request before writing, so that one made meanwhile is answered
  // after the next step rather than lost.
  bool requested = false;
  for (const Mapping& mapping : controls_) {
    if (mapping.data() != nullptr) {
      auto& control = *reinterpret_cast<sim_snapshot_control*>(mapping.data());
      requested = atomic(control.request).exchange(0) != 0 || requested;
    }
  }
  if (!requested) {
    return;
  }

  // Any buffer that isn't the latest and isn't leased. Leases are written by other
  // processes, so one that isn't a buffer is ignored.
  std::bitset<buffer_count> taken;
  const std::uint32_t latest = atomic(header().latest).load();
  if (latest < buffer_count) {
    taken.set(latest);
  }
  for (const Mapping& mapping : controls_) {
    if (mapping.data() != nullptr) {
      const std::uint32_t lease = atomic(reinterpret_cast<sim_snapshot_control*>(mapping.data())->lease).load();
      if (lease < buffer_count) {
        taken.set(lease);
      }
    }
  }
  for (std::uint32_t buffer = 0; buffer < buffer_count; ++buffer) {
    if (!taken.test(buffer)) {
      write(buffer, snapshot);
      atomic(header().latest).store(buffer);
      return;
    }
  }
}

void SnapshotPool::write(std::uint32_t buffer, const runtime::Snapshot& snapshot) {
  std::byte* const start = pool_.data() + buffers_offset_ + std::size_t{buffer} * buffer_size_;
  const std::vector<runtime::VehicleSnapshot>& vehicles = snapshot.vehicles;
  const std::vector<runtime::Obstacle>& obstacles = snapshot.obstacles->obstacles;
  const sim_snapshot header{
      .sequence = ++sequence_,
      .time = snapshot.time,
      .real_time_factor = snapshot.real_time_factor,
      .roster_version = snapshot.roster->version,
      .obstacles_version = snapshot.obstacles->version,
      .flags = snapshot.paused ? SIM_VIEW_PAUSED : 0u,
      .vehicle_count = static_cast<std::uint32_t>(std::min<std::size_t>(vehicles.size(), SIM_MAX_VEHICLES)),
      .obstacle_count = static_cast<std::uint32_t>(std::min<std::size_t>(obstacles.size(), SIM_MAX_OBSTACLES)),
      .reserved = 0,
  };
  std::memcpy(start, &header, sizeof header);

  std::byte* next = start + sizeof header;
  for (std::size_t i = 0; i < header.vehicle_count; ++i) {
    const runtime::VehicleSnapshot& vehicle = vehicles[i];
    sim_snapshot_vehicle wire{};
    copy(vehicle.state.position, wire.position);
    copy(vehicle.state.attitude, wire.attitude);
    for (std::size_t r = 0; r < SIM_MAX_ROTORS; ++r) {
      wire.rotor_speeds[r] = static_cast<float>(vehicle.state.rotor_speeds[r]);
    }
    wire.flags = (vehicle.waiting_for_controller ? SIM_VIEW_WAITING : 0u) |
                 (vehicle.controller_connected ? SIM_VIEW_CONNECTED : 0u);
    std::memcpy(next, &wire, sizeof wire);
    next += sizeof wire;
  }
  for (std::size_t i = 0; i < header.obstacle_count; ++i) {
    // Where it is now, which for a fixed obstacle is where it was placed.
    const runtime::Obstacle& obstacle = obstacles[i];
    const Pose pose = i < snapshot.obstacle_poses.size()
                          ? snapshot.obstacle_poses[i]
                          : Pose{.position = obstacle.position, .attitude = from_euler({.yaw = obstacle.yaw})};
    sim_snapshot_obstacle wire{};
    copy(pose.position, wire.position);
    copy(pose.attitude, wire.attitude);
    std::memcpy(next, &wire, sizeof wire);
    next += sizeof wire;
  }
}

SnapshotReader::SnapshotReader(UniqueFd pool, std::size_t pool_size, UniqueFd control, std::size_t control_size)
    : pool_{pool.get(), pool_size, false}, control_{control.get(), control_size, true} {
  if (pool_size < sizeof(sim_snapshot_pool) || control_size < sizeof(sim_snapshot_control)) {
    throw std::invalid_argument{"snapshot shared memory too small for its header"};
  }
  // Read once: the simulator doesn't change the layout, and checking copies guards
  // against it anyway.
  const sim_snapshot_pool& layout = header();
  buffer_count_ = layout.buffer_count;
  buffer_size_ = layout.buffer_size;
  buffers_offset_ = layout.buffers_offset;
  const bool fits = buffer_size_ >= sizeof(sim_snapshot) && buffer_size_ % alignof(sim_snapshot) == 0 &&
                    buffers_offset_ >= sizeof(sim_snapshot_pool) && buffers_offset_ % alignof(sim_snapshot) == 0 &&
                    buffers_offset_ <= pool_size &&
                    std::size_t{buffer_count_} <= (pool_size - buffers_offset_) / buffer_size_;
  if (!fits) {
    throw std::invalid_argument{"a snapshot pool whose layout doesn't fit its size"};
  }
}

const sim_snapshot_pool& SnapshotReader::header() const {
  return *reinterpret_cast<const sim_snapshot_pool*>(pool_.data());
}

sim_snapshot_control& SnapshotReader::control() const {
  return *reinterpret_cast<sim_snapshot_control*>(control_.data());
}

void SnapshotReader::request() { atomic(control().request).store(1); }

const sim_snapshot* SnapshotReader::lease() {
  // latest is only ever written by the simulator, but atomic_ref needs a non-const
  // reference; it is only loaded here.
  auto latest = std::atomic_ref<std::uint32_t>{const_cast<std::uint32_t&>(header().latest)};
  // Each retry means the simulator published again meanwhile, so this ends quickly.
  for (int attempt = 0; attempt < 16; ++attempt) {
    const std::uint32_t buffer = latest.load();
    if (buffer >= buffer_count_) {
      release();
      return nullptr;
    }
    atomic(control().lease).store(buffer);
    if (latest.load() == buffer) {
      return reinterpret_cast<const sim_snapshot*>(pool_.data() + buffers_offset_ + std::size_t{buffer} * buffer_size_);
    }
  }
  release();
  return nullptr;
}

void SnapshotReader::release() { atomic(control().lease).store(SIM_SNAPSHOT_NONE); }

std::span<const sim_snapshot_vehicle> SnapshotReader::vehicles(const sim_snapshot& snapshot) const {
  const std::size_t capacity = (buffer_size_ - sizeof(sim_snapshot)) / sizeof(sim_snapshot_vehicle);
  const auto* first = reinterpret_cast<const sim_snapshot_vehicle*>(&snapshot + 1);
  return {first, std::min<std::size_t>(snapshot.vehicle_count, capacity)};
}

std::span<const sim_snapshot_obstacle> SnapshotReader::obstacles(const sim_snapshot& snapshot) const {
  const std::span<const sim_snapshot_vehicle> vehicles = this->vehicles(snapshot);
  const std::size_t used = sizeof(sim_snapshot) + vehicles.size_bytes();
  const std::size_t capacity = (buffer_size_ - used) / sizeof(sim_snapshot_obstacle);
  const auto* first = reinterpret_cast<const sim_snapshot_obstacle*>(vehicles.data() + vehicles.size());
  return {first, std::min<std::size_t>(snapshot.obstacle_count, capacity)};
}

bool SnapshotReader::read_latest(const std::shared_ptr<const runtime::Roster>& roster, runtime::Snapshot& snapshot) {
  const sim_snapshot* const leased = lease();
  if (leased == nullptr) {
    return false;
  }
  // The obstacles' poses, if they are of the obstacles the snapshot has.
  const std::span<const sim_snapshot_obstacle> obstacles = this->obstacles(*leased);
  snapshot.obstacle_poses.clear();
  if (snapshot.obstacles && leased->obstacles_version == snapshot.obstacles->version &&
      obstacles.size() == snapshot.obstacles->obstacles.size()) {
    for (const sim_snapshot_obstacle& wire : obstacles) {
      snapshot.obstacle_poses.push_back({
          .position = {wire.position[0], wire.position[1], wire.position[2]},
          .attitude = {wire.attitude[0], wire.attitude[1], wire.attitude[2], wire.attitude[3]},
      });
    }
  }

  const std::span<const sim_snapshot_vehicle> vehicles = this->vehicles(*leased);
  const bool current = leased->roster_version == roster->version && vehicles.size() == roster->vehicles.size();
  if (current) {
    snapshot.time = leased->time;
    snapshot.real_time_factor = leased->real_time_factor;
    snapshot.paused = (leased->flags & SIM_VIEW_PAUSED) != 0;
    snapshot.roster = roster;
    snapshot.vehicles.resize(vehicles.size());
    for (std::size_t i = 0; i < vehicles.size(); ++i) {
      const sim_snapshot_vehicle& wire = vehicles[i];
      VehicleState& state = snapshot.vehicles[i].state;
      state.position = {wire.position[0], wire.position[1], wire.position[2]};
      state.attitude = {wire.attitude[0], wire.attitude[1], wire.attitude[2], wire.attitude[3]};
      for (std::size_t r = 0; r < SIM_MAX_ROTORS; ++r) {
        state.rotor_speeds[r] = wire.rotor_speeds[r];
      }
      snapshot.vehicles[i].waiting_for_controller = (wire.flags & SIM_VIEW_WAITING) != 0;
      snapshot.vehicles[i].controller_connected = (wire.flags & SIM_VIEW_CONNECTED) != 0;
    }
  }
  release();
  return current;
}

}  // namespace sim::ipc
