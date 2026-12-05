#pragma once

// Building triangle meshes from simple pieces, in whatever frame the caller works
// in. Up is -z, as in NED and FRD.

#include "render/scene.hpp"
#include "sim/math.hpp"

namespace sim::assets {

void add_triangle(render::Mesh& mesh, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& normal,
                  const render::Color& color);
void add_quad(render::Mesh& mesh, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3& normal,
              const render::Color& color);
// A box with the given half extents, rotated by yaw about z and moved to center.
void add_box(render::Mesh& mesh, const Vec3& center, const Vec3& half_extents, double yaw, const render::Color& color);
// A flat disc in a plane of constant z.
void add_disc(render::Mesh& mesh, const Vec3& center, double radius, const render::Color& color);
// An upright cylinder standing on base_center, closed at both ends.
void add_cylinder(render::Mesh& mesh, const Vec3& base_center, double radius, double height,
                  const render::Color& color);
// A square beam from a to b, without end caps.
void add_beam(render::Mesh& mesh, const Vec3& a, const Vec3& b, double width, const render::Color& color);
// An octahedron: the six points at the given radius along each axis.
void add_diamond(render::Mesh& mesh, const Vec3& center, double radius, const render::Color& color);

}  // namespace sim::assets
