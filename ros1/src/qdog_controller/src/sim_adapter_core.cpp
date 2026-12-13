#include "sim_adapter_core.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <random>
#include <utility>

namespace qdog
{
namespace
{
struct Key2
{
  int x;
  int y;
  bool operator<(const Key2 & other) const
  {
    return x < other.x || (x == other.x && y < other.y);
  }
};

struct Key3
{
  int x;
  int y;
  int z;
  bool operator<(const Key3 & other) const
  {
    if (x != other.x) return x < other.x;
    if (y != other.y) return y < other.y;
    return z < other.z;
  }
};

bool solve3(double m[3][4], double x[3])
{
  for (int col = 0; col < 3; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 3; ++row)
      if (std::abs(m[row][col]) > std::abs(m[pivot][col])) pivot = row;
    if (std::abs(m[pivot][col]) < 1e-12) return false;
    if (pivot != col)
      for (int k = col; k < 4; ++k) std::swap(m[col][k], m[pivot][k]);
    const double div = m[col][col];
    for (int k = col; k < 4; ++k) m[col][k] /= div;
    for (int row = 0; row < 3; ++row) {
      if (row == col) continue;
      const double factor = m[row][col];
      for (int k = col; k < 4; ++k) m[row][k] -= factor * m[col][k];
    }
  }
  x[0] = m[0][3];
  x[1] = m[1][3];
  x[2] = m[2][3];
  return true;
}

double smallestEigenvalue(const std::vector<Vec3> & points)
{
  const double n = static_cast<double>(points.size());
  if (n < 2.0) return 0.0;
  double mx = 0.0;
  double my = 0.0;
  for (const Vec3 & p : points) {
    mx += p.x;
    my += p.y;
  }
  mx /= n;
  my /= n;
  double cxx = 0.0;
  double cxy = 0.0;
  double cyy = 0.0;
  for (const Vec3 & p : points) {
    const double dx = p.x - mx;
    const double dy = p.y - my;
    cxx += dx * dx;
    cxy += dx * dy;
    cyy += dy * dy;
  }
  const double denom = n - 1.0;
  cxx /= denom;
  cxy /= denom;
  cyy /= denom;
  const double half = 0.5 * (cxx + cyy);
  const double root = std::sqrt(std::max(0.0, (0.5 * (cxx - cyy)) * (0.5 * (cxx - cyy)) + cxy * cxy));
  return half - root;
}
}  // namespace

SimAdapterCore::SimAdapterCore(AdapterParams params)
: params_(std::move(params))
{
}

bool SimAdapterCore::keepPoint(double x, double y, double z, double ox, double oy, double oz, double yaw)
{
  const double dx = x - ox;
  const double dy = y - oy;
  const double dz = z - oz;
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double bx = c * dx + s * dy;
  const double by = -s * dx + c * dy;
  if (z > 0.055 && bx > -0.75 && bx < 0.85 && std::abs(by) < 0.45 && dz > -0.48 && dz < 0.65)
    return false;
  return true;
}

std::vector<Vec3> SimAdapterCore::refineGround(const std::vector<Vec3> & points) const
{
  if (points.empty() || params_.ground_voxel <= 0.0) return points;
  const double voxel = params_.ground_voxel;
  std::map<Key2, std::vector<std::size_t>> buckets;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Key2 key{static_cast<int>(std::floor(points[i].x / voxel)),
                   static_cast<int>(std::floor(points[i].y / voxel))};
    buckets[key].push_back(i);
  }
  std::vector<Vec3> out = points;
  std::vector<char> drop(out.size(), 0);
  for (const auto & bucket : buckets) {
    double zmin = points[bucket.second.front()].z;
    double zmax = zmin;
    for (std::size_t index : bucket.second) {
      zmin = std::min(zmin, points[index].z);
      zmax = std::max(zmax, points[index].z);
    }
    const bool flat_floor =
      zmax <= params_.ground_flat_max_z && (zmax - zmin) <= params_.ground_flat_spread;
    for (std::size_t index : bucket.second) {
      if (out[index].z < params_.ground_clip_low) {
        drop[index] = 1;
        continue;
      }
      if ((flat_floor && out[index].z <= params_.ground_flat_max_z) || out[index].z <= 0.05)
        out[index].z = params_.ground_snap_z;
    }
  }
  std::vector<Vec3> kept;
  kept.reserve(out.size());
  for (std::size_t i = 0; i < out.size(); ++i)
    if (!drop[i]) kept.push_back(out[i]);
  return kept;
}

FloorResult SimAdapterCore::normalizeFlatFloor(
  const std::vector<Vec3> & points, double bx, double by, double bz)
{
  FloorResult result;
  result.points = points;
  if (!params_.flat_ground_mode || points.size() < 120) return result;

  std::vector<Vec3> candidates;
  candidates.reserve(points.size());
  for (const Vec3 & point : points) {
    const double dx = point.x - bx;
    const double dy = point.y - by;
    if (dx * dx + dy * dy >= 100.0) continue;
    if (point.z >= bz - 0.28) continue;
    const double expected = floor_plane_
      ? (*floor_plane_)[0] * point.x + (*floor_plane_)[1] * point.y + (*floor_plane_)[2]
      : 0.0;
    const double gate = floor_plane_ ? 0.08 : 0.07;
    if (std::abs(point.z - expected) >= gate) continue;
    candidates.push_back(point);
  }
  if (candidates.size() < 120) {
    result.skip = FloorSkip::Insufficient;
    return result;
  }
  if (candidates.size() > 1000) {
    std::vector<Vec3> sampled;
    sampled.reserve(1000);
    const double last = static_cast<double>(candidates.size() - 1);
    for (int i = 0; i < 1000; ++i) {
      const int index = static_cast<int>(last * (static_cast<double>(i) / 999.0));
      sampled.push_back(candidates[static_cast<std::size_t>(index)]);
    }
    candidates.swap(sampled);
  }

  std::mt19937 rng(17);
  std::uniform_int_distribution<int> pick(0, static_cast<int>(candidates.size()) - 1);
  std::vector<char> best;
  int best_count = -1;
  for (int trial = 0; trial < 48; ++trial) {
    int i0 = pick(rng);
    int i1 = pick(rng);
    int i2 = pick(rng);
    if (i0 == i1 || i0 == i2 || i1 == i2) continue;
    const Vec3 & a = candidates[static_cast<std::size_t>(i0)];
    const Vec3 & b = candidates[static_cast<std::size_t>(i1)];
    const Vec3 & c = candidates[static_cast<std::size_t>(i2)];
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double uz = b.z - a.z;
    const double vx = c.x - a.x;
    const double vy = c.y - a.y;
    const double vz = c.z - a.z;
    double nx = uy * vz - uz * vy;
    double ny = uz * vx - ux * vz;
    double nz = ux * vy - uy * vx;
    const double size = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (size < 1e-5) continue;
    nx /= size;
    ny /= size;
    nz /= size;
    if (std::abs(nz) < 0.995) continue;
    std::vector<char> inliers(candidates.size(), 0);
    int count = 0;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      const double dist = (candidates[i].x - a.x) * nx +
                          (candidates[i].y - a.y) * ny +
                          (candidates[i].z - a.z) * nz;
      if (std::abs(dist) < 0.025) {
        inliers[i] = 1;
        ++count;
      }
    }
    if (count > best_count) {
      best_count = count;
      best.swap(inliers);
    }
  }
  const int need = std::max(100, static_cast<int>(0.4 * static_cast<double>(candidates.size())));
  if (best_count < need) {
    result.skip = FloorSkip::NoDominant;
    return result;
  }
  std::vector<Vec3> floor;
  floor.reserve(static_cast<std::size_t>(best_count));
  for (std::size_t i = 0; i < candidates.size(); ++i)
    if (best[i]) floor.push_back(candidates[i]);
  if (smallestEigenvalue(floor) < 0.25) {
    result.skip = FloorSkip::NoArea;
    return result;
  }

  double ata[3][3] = {};
  double atb[3] = {};
  for (const Vec3 & p : floor) {
    const double row[3] = {p.x, p.y, 1.0};
    for (int r = 0; r < 3; ++r) {
      atb[r] += row[r] * p.z;
      for (int c = 0; c < 3; ++c) ata[r][c] += row[r] * row[c];
    }
  }
  double system[3][4];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) system[r][c] = ata[r][c];
    system[r][3] = atb[r];
  }
  double fit[3];
  if (!solve3(system, fit)) {
    result.skip = FloorSkip::NoDominant;
    return result;
  }
  const double current_z = fit[0] * bx + fit[1] * by + fit[2];
  const double previous_z = floor_plane_
    ? (*floor_plane_)[0] * bx + (*floor_plane_)[1] * by + (*floor_plane_)[2]
    : 0.0;
  if (std::hypot(fit[0], fit[1]) > 0.05 || std::abs(current_z) > 0.12 ||
      (floor_plane_ && std::abs(current_z - previous_z) > 0.035)) {
    result.skip = FloorSkip::Implausible;
    return result;
  }
  floor_plane_ = std::array<double, 3>{fit[0], fit[1], fit[2]};
  for (Vec3 & point : result.points) {
    const double correction = std::max(-0.15, std::min(0.15,
      point.x * fit[0] + point.y * fit[1] + fit[2]));
    point.z -= correction;
  }
  result.skip = FloorSkip::Applied;
  return result;
}

std::vector<Vec3> SimAdapterCore::dedupeVoxels(const std::vector<Vec3> & points) const
{
  if (points.empty() || params_.ground_voxel <= 0.0) return points;
  const double voxel = params_.ground_voxel;
  std::map<Key3, Vec3> best;
  for (const Vec3 & point : points) {
    const Key3 key{static_cast<int>(std::floor(point.x / voxel)),
                   static_cast<int>(std::floor(point.y / voxel)),
                   static_cast<int>(std::floor(point.z / voxel))};
    const auto it = best.find(key);
    if (it == best.end() || point.z < it->second.z) best[key] = point;
  }
  std::vector<Vec3> out;
  out.reserve(best.size());
  for (const auto & item : best) out.push_back(item.second);
  return out;
}

bool SimAdapterCore::cloudIsFresh(double now, double stamp, double max_age)
{
  if (stamp == 0.0) return false;
  const double age = now - stamp;
  return age >= -0.05 && age <= max_age;
}

std::vector<std::size_t> SimAdapterCore::cloudsToMerge(
  double now, double last_published_stamp, double max_age, double max_skew,
  const std::vector<CloudStamp> & clouds, double & newest_stamp)
{
  std::vector<std::size_t> fresh;
  newest_stamp = 0.0;
  for (std::size_t i = 0; i < clouds.size(); ++i) {
    if (!clouds[i].valid || !cloudIsFresh(now, clouds[i].stamp, max_age)) continue;
    fresh.push_back(i);
    newest_stamp = std::max(newest_stamp, clouds[i].stamp);
  }
  if (fresh.empty() || newest_stamp <= last_published_stamp) return {};
  std::vector<std::size_t> selected;
  for (std::size_t index : fresh)
    if (newest_stamp - clouds[index].stamp <= max_skew) selected.push_back(index);
  return selected;
}

GoalPose finishGlobalGoal(const GoalPose & in_odom, bool is_2d, double stamp)
{
  GoalPose goal = in_odom;
  goal.frame_id = "odom";
  if (is_2d) goal.z = 0.0;
  (void)stamp;
  return goal;
}

}  // namespace qdog
