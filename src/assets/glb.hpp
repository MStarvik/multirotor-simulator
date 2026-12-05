#pragma once

// Visual meshes as binary glTF 2.0 (.glb). glTF's axes are +Y up, +Z forward and
// +X left; the simulator's are FRD (x forward, y right, z down) for a body, and NED
// for the world, which reads the same way with north as forward. These convert
// between the two, so that a model made facing forward in any glTF tool faces
// forward in the simulator.

#include <cstddef>
#include <span>
#include <vector>

#include "render/scene.hpp"

namespace sim::assets {

// A .glb of one mesh with positions, normals and vertex colors. The same mesh
// always gives the same bytes.
[[nodiscard]] std::vector<std::byte> write_glb(const render::Mesh& mesh);

// The triangles of a .glb's default scene (or all its nodes, without one), with
// each node's transform applied, colored by vertex color times the material's base
// color factor. Textures are ignored. Throws std::invalid_argument for anything
// that isn't a valid, self-contained .glb, or that is larger than a viewer should
// draw.
[[nodiscard]] render::Mesh read_glb(std::span<const std::byte> glb);

// Most vertices a .glb may expand to.
inline constexpr std::size_t max_glb_vertices = std::size_t{1} << 22;

}  // namespace sim::assets
