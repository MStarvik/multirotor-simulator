#pragma once

#include "sim/math.hpp"

namespace sim {

enum class ObstacleShape { box, cylinder };

// Something vehicles collide with: fixed in place, or pushable.
struct ObstacleGeometry {
  ObstacleShape shape = ObstacleShape::box;
  Vec3 position{};  // The center of its base, world frame, m. Where a pushable one starts.
  // Box: length along its heading, width, height. Cylinder: diameter, unused,
  // height. m.
  Vec3 size{1.0, 1.0, 1.0};
  double yaw = 0.0;  // Heading, rad clockwise from north.
  // kg. 0 fixes it in place; anything more makes it pushable: vehicles and other
  // pushable obstacles push it, and it falls.
  double mass = 0.0;
};

}  // namespace sim
