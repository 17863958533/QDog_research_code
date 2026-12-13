#pragma once

#include <array>
#include <cmath>

namespace qdog_lidar_bridge {

// A fixed solid expressed in base_link. Rotation maps box-local axes into
// base_link. Do not substitute a swept-leg envelope for known rigid geometry.
struct FixedSelfBox {
  std::array<double, 3> center{};
  std::array<double, 3> half_size{};
  std::array<double, 9> rotation{{1., 0., 0., 0., 1., 0., 0., 0., 1.}};

  bool contains(double x, double y, double z) const {
    const std::array<double, 3> delta{{x-center[0], y-center[1], z-center[2]}};
    for (int axis=0; axis<3; ++axis) {
      double local=0.;
      for (int row=0; row<3; ++row) local+=rotation[row*3+axis]*delta[row];
      if (!std::isfinite(local) || std::abs(local)>half_size[axis]+1e-6) return false;
    }
    return true;
  }
};

}  // namespace qdog_lidar_bridge
