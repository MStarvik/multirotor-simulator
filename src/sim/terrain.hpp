#pragma once

#include <cstddef>
#include <vector>

namespace sim {

// Uneven ground: a grid of heights above the ground plane z = 0, like a map with
// north at the top. Between the samples it is flat triangles, each grid cell split
// along the diagonal from its south-west to its north-east corner.
struct TerrainGeometry {
  // Samples north to south and west to east, at least 2 and at most
  // max_terrain_samples each.
  std::size_t rows = 0;
  std::size_t columns = 0;
  // rows * columns heights, m above z = 0 (so up), row by row from the north and
  // each row from the west. None may be negative: terrain lies on the ground plane.
  std::vector<double> heights;
  double length = 1.0;  // From the first row to the last, north to south, m.
  double width = 1.0;   // From the first column to the last, west to east, m.
  double north = 0.0;   // The grid's center, world frame, m.
  double east = 0.0;

  [[nodiscard]] double height(std::size_t row, std::size_t column) const { return heights[row * columns + column]; }
  // Where a sample is, world frame, m.
  [[nodiscard]] double sample_north(std::size_t row) const {
    return north + 0.5 * length - static_cast<double>(row) * length / static_cast<double>(rows - 1);
  }
  [[nodiscard]] double sample_east(std::size_t column) const {
    return east - 0.5 * width + static_cast<double>(column) * width / static_cast<double>(columns - 1);
  }
};

inline constexpr std::size_t max_terrain_samples = 256;

}  // namespace sim
