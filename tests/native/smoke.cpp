#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include "fast3d_planner/connected_endpoint.hpp"
#include "fast3d_planner/route_height.hpp"
#include "fast3d_planner/terrain_clearance.hpp"
#include "qdog_lidar_bridge/dual_lidar_sync.hpp"
#include "qdog_controller_core.hpp"
#include "sim_adapter_core.hpp"
#include "velocity_shaper.hpp"

namespace {

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

struct Cell {
  int x, y, z;
  bool operator==(const Cell& c) const { return x == c.x && y == c.y && z == c.z; }
};

struct Hash {
  std::size_t operator()(Cell c) const {
    return (c.x * 73856093u) ^ (c.y * 19349663u) ^ (c.z * 83492791u);
  }
};
using Cells = std::unordered_set<Cell, Hash>;

void endpoints() {
  const Cell start{0, 0, 1}, goal{4, 0, 1};
  const std::vector<Cell> directions{{1, 0, 0}, {-1, 0, 0}};
  Cells floor{start, {1, 0, 1}, {3, 0, 1}, goal};
  const auto query = [&](int search_radius) {
    return fast3d::connectedEndpoint(
        start, goal, floor, directions, [](Cell, Cell) { return true; },
        [&](Cell c) {
          const double distance = std::abs(c.x - goal.x);
          return distance <= search_radius ? distance : std::numeric_limits<double>::infinity();
        },
        [] { return false; }, 10);
  };
  using Kind = fast3d::EndpointKind;
  check(query(1).kind == Kind::Disconnected, "a missing cell was crossed");
  const auto alternate = query(3);
  check(alternate.kind == Kind::Fallback && alternate.endpoint == Cell{1, 0, 1},
        "fallback left the reachable component");
  floor.insert({2, 0, 1});
  check(query(1).kind == Kind::Connected, "restoring the missing cell did not connect the goal");
}

void clearance() {
  using Clearance = fast3d::TerrainClearance<Cell, Hash>;
  Cells hits;
  for (int x = -5; x <= 5; ++x)
    for (int y = -5; y <= 5; ++y) hits.insert({x, y, 0});
  const Cell standing{0, 0, 1};
  Clearance::Detail detail;
  Clearance floor(hits, 0.1, 0.2, 0.6, 0.1, 0.3);
  check(floor.clear(standing, &detail) && detail.fitted, "flat floor fit failed");
  hits.insert({1, 0, 4});
  Clearance obstructed(hits, 0.1, 0.2, 0.6, 0.1, 0.3);
  check(!obstructed.clear(standing, &detail) && detail.blockers.size() == 1,
        "body clearance missed a raised obstacle");
}

void heights() {
  const double lower = fast3d::publishedRouteHeight(0.30, 0.20, true);
  const double upper = fast3d::publishedRouteHeight(1.70, 0.20, true);
  check(near(lower, 0.10) && near(upper - lower, 1.40), "deck separation changed");
  qdog::GoalPose goal;
  goal.z = upper;
  check(near(qdog::finishGlobalGoal(goal, false, 1.0).z, upper), "3D goal flattened");
  check(near(qdog::finishGlobalGoal(goal, true, 1.0).z, 0.0), "explicit 2D goal not flattened");
}

void timestamps() {
  using namespace qdog_lidar_bridge;
  constexpr std::uint64_t start = 1000000000;
  const auto on_limit = decidePair(start, start + 5000000, 0.005);
  const auto late = decidePair(start, start + 5000001, 0.005);
  const auto early = decidePair(start + 5000001, start, 0.005);
  check(on_limit.step == SyncStep::Fuse, "scan pair at tolerance rejected");
  check(late.step == SyncStep::DropOlder && late.drop_index == 0 &&
        early.step == SyncStep::DropOlder && early.drop_index == 1, "wrong scan discarded");
  const auto window = causalScanWindow(start, start + 10, 100);
  check(!window.contains(start + 10) && window.contains(start + 11) &&
        !window.contains(start + 100), "scan windows overlap");
}

void speed_profile() {
  qdog::VelocityShaper shaper;
  const qdog::MotionLimits limits{0.5, 0.6, 2.5};
  constexpr double dt = 0.02;
  for (double target : {0.30, 0.0}) {
    for (int i = 0; i < 60; ++i) {
      const double previous = shaper.acceleration();
      shaper.advance(target, dt, limits);
      const double a = shaper.acceleration();
      check(a <= limits.positive_accel + 1e-9 && a >= -limits.negative_accel - 1e-9,
            "acceleration out of bounds");
      check(std::abs(a - previous) <= limits.jerk * dt + 1e-9, "jerk out of bounds");
    }
    check(near(shaper.velocity(), target) && near(shaper.acceleration(), 0),
          "speed profile did not settle");
  }
}

void controller() {
  qdog::QdogControllerCore control;
  qdog::OdomSample odom;
  qdog::CommandSample cmd;
  cmd.valid = odom.valid = true;
  cmd.trajectory_flag = 1;
  cmd.position.x = 1.0;
  cmd.velocity.x = 0.3;
  const auto tick = [&](double t) {
    cmd.stamp = cmd.received = odom.stamp = odom.received = t;
    control.setOdom(odom);
    control.setCommand(cmd);
    return control.tick(t);
  };
  control.setCloudStamp(1.0, 1.0);
  const auto moving = tick(1.0);
  check(moving.twist.vx > 0 && near(moving.twist.wz, 0), "straight command rejected");
  const auto held = tick(2.0);
  check(near(held.twist.vx, 0) && near(held.twist.wz, 0), "stale cloud did not stop tracking");
}

}  // namespace

int main() {
  try {
    endpoints();
    clearance();
    heights();
    timestamps();
    speed_profile();
    controller();
    std::cout << "Passed 6 native checks.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Native check failed: " << error.what() << '\n';
    return 1;
  }
}
