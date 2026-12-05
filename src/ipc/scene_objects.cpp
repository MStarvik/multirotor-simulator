#include "ipc/scene_objects.hpp"

#include "assets/glb.hpp"
#include "assets/shapes.hpp"

namespace sim::ipc {

ObjectMaker::ObjectMaker(AssetStore& assets)
    : assets_{assets},
      box_{assets.add(assets::write_glb(assets::make_unit_box_mesh()))},
      cylinder_{assets.add(assets::write_glb(assets::make_unit_cylinder_mesh()))},
      objects_{std::make_shared<const SceneObjects>()} {}

std::shared_ptr<const SceneObjects> ObjectMaker::objects(const runtime::Snapshot& snapshot) {
  if (snapshot.roster == roster_ && snapshot.obstacles == obstacles_ && snapshot.terrain == terrain_) {
    return objects_;
  }
  roster_ = snapshot.roster;
  obstacles_ = snapshot.obstacles;
  if (snapshot.terrain != terrain_) {
    terrain_ = snapshot.terrain;
    if (terrain_) {
      terrain_asset_ = assets_.add(assets::write_glb(assets::make_terrain_mesh(terrain_->geometry, terrain_->color)));
    }
  }

  auto objects = std::make_shared<SceneObjects>();
  if (roster_) {
    objects->roster_version = roster_->version;
    for (std::size_t i = 0; i < roster_->vehicles.size(); ++i) {
      const runtime::VehicleSpec& vehicle = roster_->vehicles[i];
      runtime::Visual visual;
      if (vehicle.visual) {
        visual = *vehicle.visual;
      } else {
        // Vehicles of the same frame give the same mesh, so the store keeps one.
        visual.asset = assets_.add(assets::write_glb(assets::make_multirotor_mesh(vehicle.model)));
      }
      objects->objects.push_back({
          .name = vehicle.name,
          .kind = ObjectKind::vehicle,
          .index = i,
          .visual = visual,
          .pose = {.position = vehicle.initial_state.position, .attitude = vehicle.initial_state.attitude},
      });
    }
  }
  if (obstacles_) {
    objects->obstacles_version = obstacles_->version;
    for (std::size_t i = 0; i < obstacles_->obstacles.size(); ++i) {
      const runtime::Obstacle& obstacle = obstacles_->obstacles[i];
      const bool box = obstacle.shape == runtime::ObstacleShape::box;
      const Vec3& size = obstacle.size;
      objects->objects.push_back({
          .name = obstacle.name,
          .kind = ObjectKind::obstacle,
          .index = i,
          .visual = {.asset = box ? box_ : cylinder_,
                     .scale = box ? size : Vec3{size.x, size.x, size.z},
                     .tint = obstacle.color},
          .pose = {.position = obstacle.position, .attitude = from_euler({.yaw = obstacle.yaw})},
      });
    }
  }
  if (terrain_) {
    objects->objects.push_back({
        .name = "terrain",
        .kind = ObjectKind::terrain,
        .index = 0,
        .visual = {.asset = terrain_asset_},
        .pose = {.position = {}, .attitude = {}},
    });
  }
  objects_ = std::move(objects);
  return objects_;
}

}  // namespace sim::ipc
