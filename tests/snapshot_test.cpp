// Checks the snapshot pool in shared memory: that snapshots are written only when
// asked for, that a leased snapshot is never overwritten, that subscribers can't
// make the simulator wait, and that they can't write or resize the pool.

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <print>
#include <source_location>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "ipc/snapshot_pool.hpp"
#include "sim/multirotor.hpp"

namespace {

using sim::ipc::SnapshotPool;
using sim::ipc::SnapshotReader;
using sim::ipc::UniqueFd;

int failures = 0;

void check(bool condition, const char* what, std::source_location where = std::source_location::current()) {
  if (!condition) {
    std::println(stderr, "{}:{}: check failed: {}", where.file_name(), where.line(), what);
    ++failures;
  }
}

// A snapshot of `vehicles` vehicles at `time`, the first at altitude `time`.
sim::runtime::Snapshot make_snapshot(double time, std::size_t vehicles) {
  auto roster = std::make_shared<sim::runtime::Roster>();
  roster->version = 3;
  for (std::size_t i = 0; i < vehicles; ++i) {
    roster->vehicles.push_back({.name = "v", .model = sim::make_multirotor({}), .initial_state = {}});
  }
  auto obstacles = std::make_shared<sim::runtime::Obstacles>();
  obstacles->obstacles.push_back({.name = "box", .position = {1.0, 2.0, 0.0}});
  sim::runtime::Snapshot snapshot{.time = time, .roster = roster, .obstacles = obstacles};
  // Pushed from where it was placed.
  snapshot.obstacle_poses = {{.position = {1.5, 2.0, 0.0}, .attitude = sim::from_euler({.yaw = 0.5})}};
  snapshot.vehicles.resize(vehicles);
  if (vehicles > 0) {
    snapshot.vehicles[0].state.position.z = -time;
    snapshot.vehicles[0].state.rotor_speeds[1] = 500.0;
    snapshot.vehicles[0].controller_connected = true;
  }
  return snapshot;
}

SnapshotReader subscribe(SnapshotPool& pool, std::optional<SnapshotPool::Subscription>& subscription) {
  subscription = pool.subscribe();
  if (!subscription) {
    throw std::runtime_error{"no subscription"};
  }
  return SnapshotReader{UniqueFd{::fcntl(pool.pool_fd(), F_DUPFD_CLOEXEC, 0)}, pool.pool_size(),
                        std::move(subscription->control), SnapshotPool::control_size()};
}

void test_on_request() {
  SnapshotPool pool;
  std::optional<SnapshotPool::Subscription> subscription;
  SnapshotReader reader = subscribe(pool, subscription);

  pool.publish(make_snapshot(1.0, 2));
  check(pool.written() == 0, "nothing is written until asked for");
  check(reader.lease() == nullptr, "there is no snapshot before the first is asked for");

  reader.request();
  pool.publish(make_snapshot(2.0, 2));
  pool.publish(make_snapshot(3.0, 2));
  check(pool.written() == 1, "a request is answered once");
  const sim_snapshot* snapshot = reader.lease();
  check(snapshot != nullptr && snapshot->time == 2.0 && snapshot->vehicle_count == 2 && snapshot->roster_version == 3,
        "the snapshot is the one after the request");
  if (snapshot != nullptr) {
    const auto vehicles = reader.vehicles(*snapshot);
    check(vehicles.size() == 2 && vehicles[0].position[2] == -2.0 && vehicles[0].rotor_speeds[1] == 500.0f &&
              vehicles[0].flags == SIM_VIEW_CONNECTED,
          "the snapshot has the vehicles");
    const auto obstacles = reader.obstacles(*snapshot);
    check(obstacles.size() == 1 && obstacles[0].position[0] == 1.5 && obstacles[0].attitude[0] < 1.0,
          "the snapshot has where the obstacles are now");
  }
  reader.release();

  sim::runtime::Snapshot copy = make_snapshot(0.0, 0);
  copy.obstacle_poses.clear();
  const auto roster = make_snapshot(0.0, 2).roster;
  check(reader.read_latest(roster, copy) && copy.time == 2.0 && copy.vehicles.size() == 2 &&
            copy.vehicles[0].state.position.z == -2.0 && copy.vehicles[0].controller_connected,
        "a snapshot is read into the simulator's own type");
  check(copy.obstacle_poses.size() == 1 && copy.obstacle_poses[0].position.x == 1.5,
        "the obstacles' poses are read with them");
  auto other_obstacles = std::make_shared<sim::runtime::Obstacles>(*copy.obstacles);
  other_obstacles->version = 9;
  copy.obstacles = other_obstacles;
  check(reader.read_latest(roster, copy) && copy.obstacle_poses.empty(),
        "poses of other obstacles than the snapshot's are left out");
}

// However long a subscriber holds a snapshot, it doesn't change, and the simulator
// keeps writing newer ones.
void test_leases() {
  SnapshotPool pool;
  std::vector<std::optional<SnapshotPool::Subscription>> subscriptions(sim::ipc::max_snapshot_subscribers);
  std::vector<SnapshotReader> readers;
  for (auto& subscription : subscriptions) {
    readers.push_back(subscribe(pool, subscription));
  }
  check(!pool.subscribe(), "there are at most max_snapshot_subscribers");

  // Each leases a different snapshot and holds on to it.
  std::vector<const sim_snapshot*> held;
  for (std::size_t i = 0; i < readers.size(); ++i) {
    readers[i].request();
    pool.publish(make_snapshot(static_cast<double>(i), 1));
    held.push_back(readers[i].lease());
  }
  for (int step = 0; step < 1000; ++step) {
    readers.front().request();
    pool.publish(make_snapshot(1000.0 + step, 1));
  }
  check(pool.written() == readers.size() + 1000, "the simulator never runs out of buffers");
  bool unchanged = true;
  for (std::size_t i = 0; i < held.size(); ++i) {
    unchanged = unchanged && held[i] != nullptr && held[i]->time == static_cast<double>(i);
  }
  check(unchanged, "leased snapshots are never overwritten");
  const sim_snapshot* latest = readers.back().lease();
  check(latest != nullptr && latest->time == 1999.0, "the latest is the newest");

  // A subscriber that has gone frees its place.
  pool.unsubscribe(subscriptions.front()->slot);
  check(pool.subscribe().has_value(), "a subscriber that has gone frees its place");
}

void test_untrusted_subscribers() {
  SnapshotPool pool;
  std::optional<SnapshotPool::Subscription> subscription = pool.subscribe();
  const int control = subscription ? subscription->control.get() : -1;

  void* writable = ::mmap(nullptr, pool.pool_size(), PROT_READ | PROT_WRITE, MAP_SHARED, pool.pool_fd(), 0);
  check(writable == MAP_FAILED, "a subscriber can't map the pool writable");
  check(::ftruncate(pool.pool_fd(), 0) != 0, "a subscriber can't shrink the pool");
  check(::ftruncate(control, 0) != 0, "a subscriber can't shrink its control region");

  // A lease that isn't a buffer is ignored.
  void* mapped = ::mmap(nullptr, SnapshotPool::control_size(), PROT_READ | PROT_WRITE, MAP_SHARED, control, 0);
  check(mapped != MAP_FAILED, "a subscriber maps its control region");
  if (mapped != MAP_FAILED) {
    auto* region = static_cast<sim_snapshot_control*>(mapped);
    region->lease = 12345;
    region->request = 7;
    pool.publish(make_snapshot(1.0, 1));
    check(pool.written() == 1, "nonsense in a control region doesn't stop the simulator");
    ::munmap(mapped, SnapshotPool::control_size());
  }
}

}  // namespace

int main() {
  test_on_request();
  test_leases();
  test_untrusted_subscribers();
  if (failures == 0) {
    std::println("All snapshot checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
