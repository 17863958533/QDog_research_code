#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace fast3d
{
struct PatrolPoint
{
  double x;
  double y;
};

inline double distance(PatrolPoint a, PatrolPoint b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

class PatrolProgress
{
public:
  void begin(std::vector<PatrolPoint> path, PatrolPoint actual)
  {
    path_ = std::move(path);
    arc_.assign(path_.size(), 0.0);
    for (std::size_t i = 1; i < path_.size(); ++i)
      arc_[i] = arc_[i - 1] + distance(path_[i - 1], path_[i]);
    last_ = previous_ = actual;
    along_ = previous_along_ = 0.0;
    segment_ = 0;
  }

  double update(PatrolPoint actual)
  {
    previous_ = last_;
    last_ = actual;
    previous_along_ = along_;
    // Search near the already traversed arc. A later crossing of a loop may
    // be close in XY but cannot advance the route across untraversed legs.
    const double limit = along_ + distance(previous_, last_) + 0.35;
    double best = std::numeric_limits<double>::infinity();
    double projection = along_;
    for (std::size_t i = segment_; i + 1 < path_.size() && arc_[i] <= limit; ++i) {
      const double length = arc_[i + 1] - arc_[i];
      if (length < 1e-6 || arc_[i + 1] < along_) continue;
      const auto a = path_[i];
      const auto b = path_[i + 1];
      const double dot = ((actual.x - a.x) * (b.x - a.x) + (actual.y - a.y) * (b.y - a.y)) / length;
      const double offset = std::clamp(dot, std::max(0.0, along_ - arc_[i]), std::min(length, limit - arc_[i]));
      const PatrolPoint p{a.x + (b.x - a.x) * offset / length, a.y + (b.y - a.y) * offset / length};
      const double error = distance(actual, p);
      if (error < best) {
        best = error;
        projection = arc_[i] + offset;
      }
    }
    if (best <= 0.45) along_ = projection;
    while (segment_ + 1 < arc_.size() && arc_[segment_ + 1] <= along_) ++segment_;
    return along_;
  }

  bool crossed(std::size_t index, double corridor) const
  {
    if (index >= path_.size() || along_ + corridor < arc_[index]) return false;
    const auto gate = path_[index];
    std::size_t incoming = index;
    while (incoming > 0 && arc_[index] - arc_[incoming] < 0.15) --incoming;
    const double length = distance(path_[incoming], gate);
    if (length < 1e-6) return distance(last_, gate) <= corridor;
    double nx = (gate.x - path_[incoming].x) / length;
    double ny = (gate.y - path_[incoming].y) / length;
    std::size_t outgoing = index;
    while (outgoing + 1 < path_.size() && arc_[outgoing] - arc_[index] < 0.15) ++outgoing;
    const double after_length = distance(gate, path_[outgoing]);
    if (after_length > 1e-6) {
      const double out_x = (path_[outgoing].x - gate.x) / after_length;
      const double out_y = (path_[outgoing].y - gate.y) / after_length;
      // The bisector crosses a rounded corner even when neither sample
      // reaches the original straight segment's terminal plane.
      if (nx * out_x + ny * out_y > -0.85) { nx += out_x; ny += out_y; }
    }
    const auto signed_distance = [&](PatrolPoint point) {
      return (point.x - gate.x) * nx + (point.y - gate.y) * ny;
    };
    const double before = signed_distance(previous_);
    const double after = signed_distance(last_);
    const double dx = last_.x - previous_.x;
    const double dy = last_.y - previous_.y;
    const auto distance_at = [&](double fraction) {
      return distance(gate, {previous_.x + fraction * dx, previous_.y + fraction * dy});
    };
    if (before <= 0.0 && after >= 0.0 && after > before &&
        distance_at(-before / (after - before)) <= corridor) return true;

    // A smoothed trajectory may reach the junction tangentially, without
    // crossing its bisector on that sample. Accept the observed arc crossing
    // only when the same measured motion also came within the gate corridor.
    const double motion_squared = dx * dx + dy * dy;
    if (previous_along_ >= arc_[index] || along_ < arc_[index] || motion_squared < 1e-12) return false;
    const double closest = ((gate.x - previous_.x) * dx + (gate.y - previous_.y) * dy) / motion_squared;
    return distance_at(std::clamp(closest, 0.0, 1.0)) <= corridor;
  }

private:
  std::vector<PatrolPoint> path_;
  std::vector<double> arc_;
  PatrolPoint last_{}, previous_{};
  double along_{0.0}, previous_along_{0.0};
  std::size_t segment_{0};
};
}
