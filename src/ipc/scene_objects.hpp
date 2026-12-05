#pragma once

// Everything there is to see in a simulation, as viewers draw it: objects, each an
// asset with a scale, a tint and a pose.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "ipc/asset_store.hpp"
#include "runtime/sim_runner.hpp"

namespace sim::ipc {

enum class ObjectKind { vehicle, obstacle, terrain };

struct SceneObject {
  std::string name;
  ObjectKind kind = ObjectKind::vehicle;
  // Vehicles: its place in the snapshot's vehicles. Obstacles: in its obstacles.
  std::size_t index = 0;
  runtime::Visual visual;
  Pose pose;  // Where it is when the snapshot doesn't say.
};

// Replaced, never changed, so that viewers can tell by identity when it changes.
struct SceneObjects {
  std::uint64_t roster_version = 0;     // Of the vehicles, as in runtime::Roster.
  std::uint64_t obstacles_version = 0;  // As in runtime::Obstacles.
  std::vector<SceneObject> objects;     // The vehicles, then the obstacles, then the terrain.
};

// Makes the objects for snapshots, adding the assets they are drawn with to the
// store: one for each vehicle without a visual, made from its rotors, a unit box
// and cylinder for obstacles, and one for the terrain.
class ObjectMaker {
 public:
  // The store must outlive the maker.
  explicit ObjectMaker(AssetStore& assets);

  // The same objects as long as the snapshot's vehicles, obstacles and terrain stay
  // the same.
  [[nodiscard]] std::shared_ptr<const SceneObjects> objects(const runtime::Snapshot& snapshot);

 private:
  AssetStore& assets_;
  assets::AssetId box_;
  assets::AssetId cylinder_;
  std::shared_ptr<const runtime::Roster> roster_;
  std::shared_ptr<const runtime::Obstacles> obstacles_;
  std::shared_ptr<const runtime::Terrain> terrain_;
  assets::AssetId terrain_asset_{};
  std::shared_ptr<const SceneObjects> objects_;
};

}  // namespace sim::ipc
