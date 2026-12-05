#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <memory>
#include <span>
#include <array>
#include <vector>

#include "assets/sha256.hpp"
#include "ipc/messages.hpp"
#include "ipc/scene_objects.hpp"
#include "render/scene.hpp"
#include "runtime/options.hpp"
#include "runtime/sim_runner.hpp"

namespace sim::scene {

struct CameraSettings {
  runtime::CameraMode mode = runtime::CameraMode::follow;
  double distance = 2.4;            // From the vehicle, m. Overhead, a few times higher.
  Vec3 position{-8.0, -8.0, -3.0};  // CameraMode::fixed only: world frame, m.
};

// Gives an asset's contents, or null while it isn't there yet.
using AssetSource = std::function<const std::vector<std::byte>*(const assets::AssetId&)>;

// What is shown for a simulation snapshot: the ground, the objects (vehicles,
// obstacles and terrain, each drawn from its asset), everyone's drawings, and a
// camera following one of the vehicles. Shared by the viewer and the video
// recorder, so they show the same thing.
class SceneView {
 public:
  explicit SceneView(const CameraSettings& camera);

  // The meshes to create the renderer with; frames refer to them by index.
  [[nodiscard]] std::span<const render::Mesh> meshes() const { return meshes_; }

  // Builds meshes for the objects if they changed, or if assets they wait for have
  // arrived. Returns whether meshes() changed, so that the renderer needs them
  // again. Call with each snapshot before frame(). An object whose asset isn't
  // there yet, or isn't a valid .glb, isn't drawn.
  [[nodiscard]] bool update_meshes(const std::shared_ptr<const ipc::SceneObjects>& objects,
                                   const AssetSource& assets);

  // Rebuilds the drawings' geometry if they changed since the last call. After
  // switching to drawings from another source, call forget_drawings() first.
  void update_drawings(const ipc::VizScene& drawings);
  void forget_drawings();

  [[nodiscard]] runtime::CameraMode camera_mode() const { return camera_.mode; }
  void set_camera_mode(runtime::CameraMode mode) { camera_.mode = mode; }

  // The frame to render for a snapshot, with the camera following vehicle `follow`
  // (or looking at the origin if there is no such vehicle), for an image of the
  // given size. It refers to data in this object, so it stays valid until the next
  // call.
  [[nodiscard]] render::FrameView frame(const runtime::Snapshot& snapshot, std::size_t follow,
                                        std::uint32_t width, std::uint32_t height);

 private:
  CameraSettings camera_;
  struct Variant {
    assets::AssetId asset;
    std::array<float, 3> tint;
    bool greyed;
    auto operator<=>(const Variant&) const = default;
  };

  // The ground, then a mesh for each asset, tint and greying the objects use.
  std::vector<render::Mesh> meshes_;
  std::map<assets::AssetId, render::Mesh> decoded_;  // Assets that have arrived, as meshes.
  // What meshes_ were built for, and each object's mesh, and greyed mesh for a
  // vehicle without a flight controller, if its asset is there.
  std::shared_ptr<const ipc::SceneObjects> objects_;
  bool waiting_for_assets_ = false;
  std::vector<std::optional<std::size_t>> object_meshes_;
  std::vector<std::optional<std::size_t>> greyed_meshes_;
  bool have_drawings_ = false;
  std::uint64_t drawings_version_ = 0;
  std::vector<render::Vertex> drawing_vertices_;
  std::vector<render::DrawItem> items_;
};

}  // namespace sim::scene
