#include "scene/scene_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <print>
#include <stdexcept>
#include <numbers>
#include <utility>

#include "assets/glb.hpp"
#include "scene/meshes.hpp"
#include "scene/transform.hpp"

namespace sim::scene {
namespace {

constexpr std::size_t ground_mesh = 0;  // In meshes_.

constexpr double ground_tile_size = 1.0;  // m
// Large enough that the edge is always past the fog in mesh.frag, which hides it.
constexpr int ground_tiles_per_side = 240;

// The follow camera looks at the vehicle from a fixed direction: south-west of it
// and above (the world frame is NED, so up is -z).
constexpr Vec3 follow_direction{-2.0, -0.9, -0.9};
constexpr double chase_elevation = 0.35;         // rad above the horizon, behind the vehicle.
constexpr double overhead_height_factor = 4.0;  // Times the camera distance.
constexpr double min_camera_height = 0.3;       // m
constexpr double vertical_fov = std::numbers::pi / 3.0;
constexpr double near_plane = 0.05;  // m
constexpr double far_plane = 200.0;  // m

constexpr std::array sky_color{0.42f, 0.60f, 0.85f, 1.0f};  // Also the fog color in mesh.frag.

}  // namespace

SceneView::SceneView(const CameraSettings& camera)
    : camera_{camera},
      meshes_{make_ground_mesh(ground_tile_size, ground_tiles_per_side)} {}

bool SceneView::update_meshes(const std::shared_ptr<const ipc::SceneObjects>& objects, const AssetSource& assets) {
  // By identity, not version, since they may come from another simulator.
  if (objects == objects_ && !waiting_for_assets_) {
    return false;
  }
  bool decoded_any = false;
  waiting_for_assets_ = false;
  if (objects) {
    for (const ipc::SceneObject& object : objects->objects) {
      const assets::AssetId& id = object.visual.asset;
      if (decoded_.contains(id)) {
        continue;
      }
      const std::vector<std::byte>* contents = assets(id);
      if (contents == nullptr) {
        waiting_for_assets_ = true;
        continue;
      }
      render::Mesh mesh;
      try {
        mesh = assets::read_glb(*contents);
      } catch (const std::invalid_argument& error) {
        std::println(stderr, "warning: can't draw {} with asset {}: {}", object.name, assets::to_string(id),
                     error.what());
      }
      decoded_.emplace(id, std::move(mesh));
      decoded_any = true;
    }
  }
  if (objects == objects_ && !decoded_any) {
    return false;
  }
  objects_ = objects;

  meshes_.resize(ground_mesh + 1);
  object_meshes_.clear();
  greyed_meshes_.clear();
  std::map<Variant, std::size_t> variants;
  const auto variant = [&](const runtime::Visual& visual, bool greyed) -> std::optional<std::size_t> {
    const auto mesh = decoded_.find(visual.asset);
    if (mesh == decoded_.end() || mesh->second.vertices.empty()) {
      return std::nullopt;
    }
    const auto [entry, added] = variants.try_emplace({visual.asset, visual.tint, greyed}, meshes_.size());
    if (added) {
      render::Mesh tinted = mesh->second;
      for (render::Vertex& vertex : tinted.vertices) {
        for (std::size_t c = 0; c < 3; ++c) {
          vertex.color[c] *= visual.tint[c];
        }
      }
      meshes_.push_back(greyed ? scene::greyed(std::move(tinted)) : std::move(tinted));
    }
    return entry->second;
  };
  for (const ipc::SceneObject& object : objects_ ? objects_->objects : std::vector<ipc::SceneObject>{}) {
    object_meshes_.push_back(variant(object.visual, false));
    greyed_meshes_.push_back(object.kind == ipc::ObjectKind::vehicle ? variant(object.visual, true) : std::nullopt);
  }
  return true;
}

void SceneView::update_drawings(const ipc::VizScene& drawings) {
  if (have_drawings_ && drawings.version == drawings_version_) {
    return;
  }
  have_drawings_ = true;
  drawings_version_ = drawings.version;
  drawing_vertices_ = make_drawings_mesh(drawings).vertices;
}

void SceneView::forget_drawings() {
  have_drawings_ = false;
  drawing_vertices_.clear();
}

render::FrameView SceneView::frame(const runtime::Snapshot& snapshot, std::size_t follow,
                                   std::uint32_t width, std::uint32_t height) {
  const VehicleState* vehicle = follow < snapshot.vehicles.size() ? &snapshot.vehicles[follow].state : nullptr;
  const Vec3 target = vehicle != nullptr ? vehicle->position : Vec3{};
  const double distance = camera_.distance;

  Vec3 eye;
  Vec3 up{0.0, 0.0, -1.0};
  switch (camera_.mode) {
    case runtime::CameraMode::follow:
      eye = target + distance * normalized(follow_direction);
      break;
    case runtime::CameraMode::chase: {
      // Turns with the vehicle's heading, but not with its roll and pitch.
      const double yaw = vehicle != nullptr ? to_euler(vehicle->attitude).yaw : 0.0;
      eye = target + distance * Vec3{-std::cos(yaw) * std::cos(chase_elevation),
                                     -std::sin(yaw) * std::cos(chase_elevation), -std::sin(chase_elevation)};
      break;
    }
    case runtime::CameraMode::overhead:
      eye = target + Vec3{0.0, 0.0, -overhead_height_factor * distance};
      up = {1.0, 0.0, 0.0};  // North at the top of the image.
      break;
    case runtime::CameraMode::fixed:
      eye = camera_.position;
      break;
  }
  if (camera_.mode != runtime::CameraMode::fixed) {
    eye.z = std::min(eye.z, -min_camera_height);
  }

  const double aspect = static_cast<double>(width) / static_cast<double>(height);
  const Mat4 view_projection =
      multiply(perspective(vertical_fov, aspect, near_plane, far_plane), look_at(eye, target, up));

  // The ground is finite, so keep it centered under the followed vehicle. Moving it
  // in steps of two tiles keeps the checker pattern in place.
  const double ground_step = 2.0 * ground_tile_size;
  const Vec3 ground_offset{std::round(target.x / ground_step) * ground_step,
                           std::round(target.y / ground_step) * ground_step, 0.0};

  items_.clear();
  items_.push_back({.mesh = ground_mesh, .model = translation(ground_offset)});
  const std::vector<ipc::SceneObject> no_objects;
  const std::vector<ipc::SceneObject>& objects = objects_ ? objects_->objects : no_objects;
  // The snapshot's vehicles and obstacles are these objects' if their versions match.
  const bool vehicles_match = objects_ && snapshot.roster && snapshot.roster->version == objects_->roster_version;
  const bool obstacles_match =
      objects_ && snapshot.obstacles && snapshot.obstacles->version == objects_->obstacles_version;
  for (std::size_t i = 0; i < objects.size() && i < object_meshes_.size(); ++i) {
    const ipc::SceneObject& object = objects[i];
    Pose pose = object.pose;
    std::optional<std::size_t> mesh = object_meshes_[i];
    if (object.kind == ipc::ObjectKind::vehicle && vehicles_match && object.index < snapshot.vehicles.size()) {
      const runtime::VehicleSnapshot& shown = snapshot.vehicles[object.index];
      pose = {.position = shown.state.position, .attitude = shown.state.attitude};
      if (!shown.controller_connected) {
        mesh = greyed_meshes_[i];
      }
    } else if (object.kind == ipc::ObjectKind::obstacle && obstacles_match &&
               object.index < snapshot.obstacle_poses.size()) {
      pose = snapshot.obstacle_poses[object.index];
    }
    if (mesh) {
      items_.push_back(
          {.mesh = *mesh, .model = multiply(rigid_transform(pose.position, pose.attitude), scaling(object.visual.scale))});
    }
  }
  return {
      .view_projection = view_projection,
      .clear_color = sky_color,
      .items = items_,
      .world_vertices = drawing_vertices_,
  };
}

}  // namespace sim::scene
