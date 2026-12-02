#pragma once

#include "sim/math.hpp"

namespace sim {

enum class ObstacleShape { box, cylinder };

// Something fixed in place that vehicles collide with.
struct ObstacleGeometry {
  ObstacleShape shape = ObstacleShape::box;
  Vec3 position{};  // The center of its base, world frame, m.
  // Box: length along its heading, width, height. Cylinder: diameter, unused,
  // height. m.
  Vec3 size{1.0, 1.0, 1.0};
  double yaw = 0.0;  // Heading, rad clockwise from north.
};

}  // namespace sim
