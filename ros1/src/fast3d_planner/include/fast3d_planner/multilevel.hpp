#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace fast3d {
namespace multilevel {

// The radius bounds a cube. Rank candidates by Euclidean distance inside
// that cube, even if the closest candidate lies on a later Chebyshev shell.
template <class Cell, class Legal>
bool snap(const Cell& seed, int radius, const Legal& legal, Cell& result) {
  if (radius < 0) return false;
  if (legal(seed)) {
    result = seed;
    return true;
  }
  double best = std::numeric_limits<double>::infinity();
  for (int dz = -radius; dz <= radius; ++dz)
    for (int dy = -radius; dy <= radius; ++dy)
      for (int dx = -radius; dx <= radius; ++dx) {
        const double d2 = double(dx) * dx + double(dy) * dy + double(dz) * dz;
        if (d2 >= best) continue;
        Cell candidate{seed.x + dx, seed.y + dy, seed.z + dz};
        if (!legal(candidate)) continue;
        result = candidate;
        best = d2;
      }
  return std::isfinite(best);
}

// A diagonal needs two traversable flanks. Each may lie at either
// endpoint's elevation. Purely vertical hops cannot cross decks.
template <class Cell, class Legal>
bool admissible(const Cell& a, const Cell& b, const Legal& legal) {
  const int dx = b.x - a.x, dy = b.y - a.y;
  if ((!dx && !dy) || std::abs(dx) > 1 || std::abs(dy) > 1 ||
      std::abs(a.z - b.z) > 1) return false;
  if (!dx || !dy) return true;
  auto flank = [&](int x, int y) {
    return legal(Cell{x, y, a.z}) || legal(Cell{x, y, b.z});
  };
  return flank(b.x, a.y) && flank(a.x, b.y);
}

// Geometry is measured before applying the no-entry mask. An edited
// exclusion on a flat floor has a boundary, but it does not create a drop.
template <class Cell, class Supported>
double margin(const Cell& p, double resolution, const Supported& supported,
              double cap = 1.60) {
  if (!(resolution > 0.0) || !(cap > 0.0)) return 0.0;
  const int r = static_cast<int>(std::ceil(cap / resolution));
  double best = cap;
  for (int i = -r; i <= r; ++i)
    for (int j = -r; j <= r; ++j) {
      if (i == 0 && j == 0) continue;
      // Distance to the footprint of a cell, not to its center.
      const double distance = resolution * std::hypot(
          std::max(0.0, std::abs(i) - 0.5), std::max(0.0, std::abs(j) - 0.5));
      if (distance >= best) continue;
      const int dz = 1 + static_cast<int>(0.32 * std::hypot(i, j));
      bool found = false;
      for (int k = -dz; k <= dz; ++k)
        if (supported(Cell{p.x + i, p.y + j, p.z + k})) {
          found = true;
          break;
        }
      if (!found) best = distance;
    }
  return best;
}

inline double penalty(double distance, double target) {
  if (!(target > 0.0) || distance >= target) return 0.0;
  const double deficit = 1.0 - distance / target;
  return deficit * deficit;
}

}  // namespace multilevel
}  // namespace fast3d
