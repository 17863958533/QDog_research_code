#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <numeric>
#include <string>
#include <unordered_set>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/sample_consensus/sac_model_perpendicular_plane.h>
#include <pcl/segmentation/sac_segmentation.h>

namespace qdog_lidar_bridge {

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

struct RegistrationResult {
  Eigen::Matrix4f saved_from_live = Eigen::Matrix4f::Identity();
  double fitness_m2 = std::numeric_limits<double>::infinity();
  double overlap = 0.0;
  std::size_t source_structure_points = 0;
  std::size_t target_structure_points = 0;
  bool accepted = false;
  std::string stage = "waiting_structure";
  std::string reason;
  double score = 0.0;
  double runner_up_score = 0.0;
  double raw_overlap = 0.0;
  double raw_fitness_m2 = std::numeric_limits<double>::infinity();
  std::size_t candidates = 0;
  double elapsed_s = 0.0;
};

struct RegistrationOptions {
  double max_seconds = 20.0;
  std::function<bool()> cancelled;
  std::function<void(const RegistrationResult &)> progress;
  bool has_initial_guess = false;
  Eigen::Matrix4f initial_guess = Eigen::Matrix4f::Identity();
};

inline bool validSavedMap(const pcl::PointCloud<pcl::PointXYZI> &cloud,
                          std::size_t max_points = 2000000) {
  if (cloud.size() < 1000 || cloud.size() > max_points) return false;
  for (const auto &point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity)) return false;
  }
  return true;
}

// A gravity-aligned floor lets us compare upright structure in XY and height.
// The saved map is kept in full; only the live sensor range is already bounded
// by the map publisher.
inline Cloud::Ptr structureCloud(const Cloud &input, float voxel_size = 0.20f) {
  auto bounded = Cloud::Ptr(new Cloud);
  bounded->reserve(input.size());
  for (const auto &point : input.points) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
        std::abs(point.z) < 20.0f) {
      bounded->push_back(point);
    }
  }
  if (bounded->size() < 200) return Cloud::Ptr(new Cloud);

  pcl::VoxelGrid<Point> voxel;
  voxel.setInputCloud(bounded);
  voxel.setLeafSize(voxel_size, voxel_size, voxel_size);
  auto reduced = Cloud::Ptr(new Cloud);
  voxel.filter(*reduced);
  if (reduced->size() < 200) return Cloud::Ptr(new Cloud);

  // A horizontal floor by itself gives no reliable XY registration. Fit it,
  // then register only points standing above the plane (boxes, walls, fence).
  pcl::SACSegmentation<Point> plane;
  plane.setOptimizeCoefficients(true);
  plane.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  plane.setMethodType(pcl::SAC_RANSAC);
  plane.setAxis(Eigen::Vector3f::UnitZ());
  plane.setEpsAngle(0.25);
  plane.setDistanceThreshold(0.08);
  plane.setMaxIterations(200);
  plane.setInputCloud(reduced);
  pcl::PointIndices inliers;
  pcl::ModelCoefficients coefficients;
  plane.segment(inliers, coefficients);
  if (coefficients.values.size() != 4 || inliers.indices.size() < 100) {
    return Cloud::Ptr(new Cloud);
  }
  Eigen::Vector3f normal(coefficients.values[0], coefficients.values[1], coefficients.values[2]);
  float offset = coefficients.values[3];
  if (normal.z() < 0) { normal = -normal; offset = -offset; }
  if (normal.z() < 0.94f) return Cloud::Ptr(new Cloud);

  auto structure = Cloud::Ptr(new Cloud);
  structure->reserve(reduced->size());
  for (const auto &point : reduced->points) {
    const float height = normal.dot(point.getVector3fMap()) + offset;
    if (height > 0.18f && height < 2.5f) structure->push_back(point);
  }
  return structure;
}

inline bool hasTwoDimensionalStructure(const Cloud &cloud) {
  if (cloud.size() < 100) return false;
  Eigen::Vector2f mean = Eigen::Vector2f::Zero();
  for (const auto &point : cloud.points) mean += Eigen::Vector2f(point.x, point.y);
  mean /= static_cast<float>(cloud.size());
  Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
  for (const auto &point : cloud.points) {
    const Eigen::Vector2f delta = Eigen::Vector2f(point.x, point.y) - mean;
    covariance.noalias() += delta * delta.transpose();
  }
  covariance /= static_cast<float>(cloud.size());
  // A single wall/rail has almost no lateral spread; its along-wall offset
  // cannot be determined reliably from point-to-point ICP.
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f>(covariance).eigenvalues()[0] >= 0.25f;
}

namespace detail {

inline float wrapYaw(float angle) {
  while (angle > static_cast<float>(M_PI)) angle -= static_cast<float>(2 * M_PI);
  while (angle < static_cast<float>(-M_PI)) angle += static_cast<float>(2 * M_PI);
  return angle;
}

inline Eigen::Matrix4f pose(float x, float y, float z, float yaw) {
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix.block<3, 3>(0, 0) = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  matrix.block<3, 1>(0, 3) = Eigen::Vector3f(x, y, z);
  return matrix;
}

struct Grid2d {
  static constexpr float resolution = 0.5f;
  float min_x = 0, min_y = 0, max_x = 0, max_y = 0;
  int width = 0, height = 0;
  std::vector<unsigned char> cells;
  explicit Grid2d(const Cloud &cloud) {
    min_x = min_y = std::numeric_limits<float>::infinity();
    max_x = max_y = -std::numeric_limits<float>::infinity();
    for (const auto &p : cloud) {
      min_x = std::min(min_x, p.x); min_y = std::min(min_y, p.y);
      max_x = std::max(max_x, p.x); max_y = std::max(max_y, p.y);
    }
    min_x -= 2.0f; min_y -= 2.0f; max_x += 2.0f; max_y += 2.0f;
    width = static_cast<int>(std::ceil((max_x - min_x) / resolution)) + 1;
    height = static_cast<int>(std::ceil((max_y - min_y) / resolution)) + 1;
    // A huge sparse map must not allocate an unbounded dense search grid.
    if (width < 1 || height < 1 || width > 1000 || height > 1000) {
      width = height = 0;
      return;
    }
    cells.assign(static_cast<std::size_t>(width * height), 0);
    for (const auto &p : cloud) {
      const int x = static_cast<int>(std::lround((p.x - min_x) / resolution));
      const int y = static_cast<int>(std::lround((p.y - min_y) / resolution));
      for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
        if (std::abs(dx) + std::abs(dy) > 1) continue;
        const int xx = x + dx, yy = y + dy;
        if (xx >= 0 && xx < width && yy >= 0 && yy < height) cells[yy * width + xx] = 1;
      }
    }
  }
  bool hit(float x, float y) const {
    const int ix = static_cast<int>(std::lround((x - min_x) / resolution));
    const int iy = static_cast<int>(std::lround((y - min_y) / resolution));
    return ix >= 0 && ix < width && iy >= 0 && iy < height && cells[iy * width + ix];
  }
};

struct Seed {
  float x = 0, y = 0, z = 0, yaw = 0, score = 0;
};

inline bool samePose(const Seed &a, const Seed &b) {
  return std::hypot(a.x - b.x, a.y - b.y) < 0.35f &&
         std::abs(wrapYaw(a.yaw - b.yaw)) < 0.10f && std::abs(a.z - b.z) < 0.25f;
}

inline float centroidZ(const Cloud &cloud) {
  double sum = 0;
  for (const auto &p : cloud) sum += p.z;
  return static_cast<float>(sum / cloud.size());
}

inline std::vector<Point> sampleCloud(const Cloud &cloud, std::size_t count) {
  std::vector<Point> out;
  const std::size_t stride = std::max<std::size_t>(1, cloud.size() / count);
  out.reserve((cloud.size() + stride - 1) / stride);
  for (std::size_t i = 0; i < cloud.size(); i += stride) out.push_back(cloud[i]);
  return out;
}

inline float score2d(const Grid2d &grid, const std::vector<Point> &samples,
                     float c, float s, float x, float y) {
  unsigned matched = 0;
  for (const auto &p : samples) matched += grid.hit(c * p.x - s * p.y + x,
                                                   s * p.x + c * p.y + y);
  return static_cast<float>(matched) / samples.size();
}

inline std::int64_t key3d(int x, int y, int z) {
  // 21 bits per signed coordinate. The grid bounds checked above fit easily.
  return ((static_cast<std::int64_t>(x + 1048576) & 2097151) << 42) |
         ((static_cast<std::int64_t>(y + 1048576) & 2097151) << 21) |
         (static_cast<std::int64_t>(z + 1048576) & 2097151);
}

inline float score3d(const std::unordered_set<std::int64_t> &occupied,
                     const std::vector<Point> &samples, const Seed &seed) {
  const float c = std::cos(seed.yaw), s = std::sin(seed.yaw);
  unsigned matched = 0;
  for (const auto &p : samples) {
    const int x = static_cast<int>(std::lround((c*p.x - s*p.y + seed.x) * 2));
    const int y = static_cast<int>(std::lround((s*p.x + c*p.y + seed.y) * 2));
    const int z = static_cast<int>(std::lround((p.z + seed.z) * 2));
    bool hit = false;
    for (int dz=-1;dz<=1&&!hit;++dz) for (int dy=-1;dy<=1&&!hit;++dy)
      for (int dx=-1;dx<=1;++dx) if (occupied.count(key3d(x+dx,y+dy,z+dz))) {hit=true;break;}
    matched += hit;
  }
  return static_cast<float>(matched) / samples.size();
}

inline RegistrationResult evaluate(const Cloud::Ptr &target, const Cloud::Ptr &source,
                                   const pcl::KdTreeFLANN<Point> &tree,
                                   const Cloud &raw_live,
                                   const pcl::KdTreeFLANN<Point> &raw_tree,
                                   const Seed &seed) {
  RegistrationResult result;
  pcl::IterativeClosestPoint<Point, Point> icp;
  icp.setInputSource(source);
  icp.setInputTarget(target);
  icp.setMaxCorrespondenceDistance(1.25);
  icp.setMaximumIterations(35);
  icp.setTransformationEpsilon(1e-7);
  icp.setEuclideanFitnessEpsilon(1e-6);
  Cloud aligned;
  icp.align(aligned, pose(seed.x, seed.y, seed.z, seed.yaw));
  if (!icp.hasConverged()) {result.reason = "icp_failed"; return result;}
  result.saved_from_live = icp.getFinalTransformation();
  if (!result.saved_from_live.allFinite() ||
      result.saved_from_live.block<3,3>(0,0).col(2).dot(Eigen::Vector3f::UnitZ()) < 0.94f) {
    result.reason = "invalid_transform"; return result;
  }
  std::size_t matched = 0;
  double sum_sq = 0;
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  Eigen::Matrix2d second = Eigen::Matrix2d::Zero();
  for (const auto &p : aligned) {
    std::vector<int> index(1); std::vector<float> sq_distance(1);
    if (tree.nearestKSearch(p, 1, index, sq_distance) == 1 && sq_distance[0] < 0.35f * 0.35f) {
      ++matched; sum_sq += sq_distance[0];
      const Eigen::Vector2d xy(p.x, p.y);
      mean += xy; second.noalias() += xy * xy.transpose();
    }
  }
  result.overlap = aligned.empty() ? 0.0 : static_cast<double>(matched) / aligned.size();
  result.fitness_m2 = matched ? sum_sq / matched : std::numeric_limits<double>::infinity();
  if (matched) {
    mean /= static_cast<double>(matched);
    const Eigen::Matrix2d covariance = second / static_cast<double>(matched) - mean * mean.transpose();
    if (Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(covariance).eigenvalues()[0] < 0.25) {
      result.reason = "degenerate_match"; return result;
    }
  }
  // Hold out the original surface, including the ground and low objects.
  // Structure points alone can align equally well to a repeated wall/rail.
  const auto raw_samples = sampleCloud(raw_live, 2500);
  std::size_t raw_matches = 0;
  double raw_sum_sq = 0.0;
  for (const auto &p : raw_samples) {
    const Eigen::Vector4f moved = result.saved_from_live * Eigen::Vector4f(p.x,p.y,p.z,1.0f);
    const Point query(moved.x(),moved.y(),moved.z());
    std::vector<int> index(1); std::vector<float> distance(1);
    if (raw_tree.nearestKSearch(query,1,index,distance)==1 && distance[0] < 0.35f*0.35f) {
      ++raw_matches; raw_sum_sq += distance[0];
    }
  }
  result.raw_overlap = static_cast<double>(raw_matches) / raw_samples.size();
  result.raw_fitness_m2 = raw_matches ? raw_sum_sq / raw_matches :
      std::numeric_limits<double>::infinity();
  const double structure_score = result.overlap * std::exp(-result.fitness_m2 / 0.08);
  const double surface_score = result.raw_overlap * std::exp(-result.raw_fitness_m2 / 0.08);
  result.score = std::min(structure_score,surface_score);
  result.accepted = result.overlap >= 0.55 && result.fitness_m2 <= 0.04 &&
                    result.raw_overlap >= 0.55 && result.raw_fitness_m2 <= 0.0625;
  result.reason = result.accepted ? "" : result.overlap < 0.55 || result.fitness_m2 > 0.04 ?
      "insufficient_overlap" : "insufficient_surface_match";
  return result;
}

}  // namespace detail

inline RegistrationResult registerMaps(const Cloud &saved, const Cloud &live,
                                       std::size_t min_structure_points = 100,
                                       const RegistrationOptions &options = {}) {
  using Clock = std::chrono::steady_clock;
  const auto started = Clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(Clock::now() - started).count(); };
  RegistrationResult result;
  const auto emit = [&](const char *stage, const char *reason = "") {
    result.stage = stage; result.reason = reason; result.elapsed_s = elapsed();
    if (options.progress) options.progress(result);
  };
  const auto abort = [&]() -> bool {
    if (options.cancelled && options.cancelled()) { emit("rejected", "cancelled"); return true; }
    if (elapsed() >= options.max_seconds) { emit("rejected", "timeout"); return true; }
    return false;
  };
  auto target = structureCloud(saved);
  auto source = structureCloud(live);
  result.target_structure_points = target->size();
  result.source_structure_points = source->size();
  if (target->size() < min_structure_points || source->size() < min_structure_points ||
      !hasTwoDimensionalStructure(*target) || !hasTwoDimensionalStructure(*source)) {
    emit("waiting_structure", "insufficient_structure");
    return result;
  }
  emit("global_search");
  if (abort()) return result;
  detail::Grid2d grid(*target);
  if (!grid.width) { emit("rejected", "search_area_too_large"); return result; }
  Eigen::Vector2f center = Eigen::Vector2f::Zero();
  for (const auto &p : *source) center += Eigen::Vector2f(p.x, p.y);
  center /= static_cast<float>(source->size());
  const auto sampled = detail::sampleCloud(*source, 400);
  std::vector<Point> centered = sampled;
  for (auto &p : centered) { p.x -= center.x(); p.y -= center.y(); }
  std::vector<detail::Seed> scored;
  const float stride = 1.0f;
  if (options.has_initial_guess &&
      (!options.initial_guess.allFinite() ||
       options.initial_guess.block<3,3>(0,0).col(2).dot(Eigen::Vector3f::UnitZ()) < 0.94f)) {
    emit("rejected", "invalid_initial_guess"); return result;
  }
  const float guessed_yaw = options.has_initial_guess ?
      std::atan2(options.initial_guess(1,0), options.initial_guess(0,0)) : 0.0f;
  const int yaw_count = options.has_initial_guess ? 7 : 24;
  for (int yaw_index = 0; yaw_index < yaw_count; ++yaw_index) {
    if (abort()) return result;
    const float yaw = options.has_initial_guess ?
        guessed_yaw + static_cast<float>((yaw_index - 3) * M_PI / 18.0) :
        static_cast<float>(yaw_index * M_PI / 12.0);
    const float c = std::cos(yaw), s = std::sin(yaw);
    const float guessed_center_x = options.initial_guess(0,3) + c*center.x() - s*center.y();
    const float guessed_center_y = options.initial_guess(1,3) + s*center.x() + c*center.y();
    const float min_y = options.has_initial_guess ? guessed_center_y - 2.0f : grid.min_y;
    const float max_y = options.has_initial_guess ? guessed_center_y + 2.0f : grid.max_y;
    const float min_x = options.has_initial_guess ? guessed_center_x - 2.0f : grid.min_x;
    const float max_x = options.has_initial_guess ? guessed_center_x + 2.0f : grid.max_x;
    for (float y = min_y; y <= max_y; y += stride) {
      if (abort()) return result;
      for (float x = min_x; x <= max_x; x += stride) {
        const float value = detail::score2d(grid, centered, c, s, x, y);
        if (value >= 0.16f) scored.push_back({x - c*center.x()+s*center.y(),
                                               y - s*center.x()-c*center.y(), 0, yaw, value});
      }
    }
  }
  if (scored.empty()) { emit("rejected", "insufficient_overlap"); return result; }
  std::sort(scored.begin(), scored.end(), [](const auto &a,const auto &b){return a.score>b.score;});
  std::vector<detail::Seed> peaks;
  for (const auto &candidate : scored) {
    if (peaks.size() >= 48 || candidate.score < scored.front().score * 0.65f) break;
    bool duplicate = false;
    for (const auto &peak : peaks) {
      if (std::hypot(candidate.x - peak.x,candidate.y - peak.y) < 1.5f &&
          std::abs(detail::wrapYaw(candidate.yaw - peak.yaw)) < 0.45f) {duplicate=true;break;}
    }
    if (!duplicate) peaks.push_back(candidate);
  }
  if (peaks.empty()) { emit("rejected", "insufficient_overlap"); return result; }
  // Relative height is unknown on terrain. Score a small vertical search
  // only for the strongest spatially distinct XY/yaw peaks.
  const auto sample3d = detail::sampleCloud(*source, 250);
  std::unordered_set<std::int64_t> occupied;
  occupied.reserve(target->size() * 2);
  for (const auto &p : *target) occupied.insert(detail::key3d(
      static_cast<int>(std::lround(p.x*2)),static_cast<int>(std::lround(p.y*2)),
      static_cast<int>(std::lround(p.z*2))));
  const float center_z = options.has_initial_guess ? options.initial_guess(2,3) :
      detail::centroidZ(*target) - detail::centroidZ(*source);
  std::vector<detail::Seed> refined;
  for (const auto &peak : peaks) {
    if (abort()) return result;
    detail::Seed best = peak; best.score = -1;
    const float z_range = options.has_initial_guess ? 2.0f : 4.0f;
    for (float dz = center_z - z_range; dz <= center_z + z_range + .01f; dz += 0.5f) {
      auto candidate = peak; candidate.z = dz;
      candidate.score = detail::score3d(occupied, sample3d, candidate);
      if (candidate.score > best.score) best = candidate;
    }
    if (best.score >= 0.15f) refined.push_back(best);
  }
  // A user's coarse guess is itself a strong seed. A grid cell should never
  // be allowed to displace an exact or near-exact manual prior.
  if (options.has_initial_guess) {
    refined.push_back({options.initial_guess(0,3),options.initial_guess(1,3),
        options.initial_guess(2,3),guessed_yaw,1.0f});
  }
  if (refined.empty()) { emit("rejected", "insufficient_overlap"); return result; }
  std::sort(refined.begin(),refined.end(),[](const auto&a,const auto&b){return a.score>b.score;});
  emit("refining");
  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  Cloud::Ptr raw_target(new Cloud);
  pcl::VoxelGrid<Point> raw_voxel;
  raw_voxel.setInputCloud(saved.makeShared());
  raw_voxel.setLeafSize(0.15f,0.15f,0.15f);
  raw_voxel.filter(*raw_target);
  pcl::KdTreeFLANN<Point> raw_tree;
  raw_tree.setInputCloud(raw_target);
  std::vector<RegistrationResult> distinct;
  for (const auto &seed : refined) {
    // Scores are ordered from a coarse 3D check. The search budget is bounded;
    // unexamined modes mean that a result is not a proof of global uniqueness.
    if (result.candidates >= 24) break;
    if (abort()) return result;
    if (distinct.size() >= 3 && seed.score < refined.front().score * 0.65f) break;
    const auto candidate = detail::evaluate(target, source, tree, live, raw_tree, seed);
    ++result.candidates;
    if (candidate.reason == "icp_failed" || candidate.reason == "invalid_transform" ||
        candidate.reason == "degenerate_match") continue;
    auto pose = detail::Seed{};
    pose.x = candidate.saved_from_live(0,3); pose.y = candidate.saved_from_live(1,3);
    pose.z = candidate.saved_from_live(2,3);
    pose.yaw = std::atan2(candidate.saved_from_live(1,0),candidate.saved_from_live(0,0));
    bool merged = false;
    for (auto &existing : distinct) {
      auto previous = detail::Seed{};
      previous.x=existing.saved_from_live(0,3);previous.y=existing.saved_from_live(1,3);
      previous.z=existing.saved_from_live(2,3);
      previous.yaw=std::atan2(existing.saved_from_live(1,0),existing.saved_from_live(0,0));
      if (detail::samePose(previous,pose)) {
        if (candidate.score > existing.score) existing=candidate;
        merged=true;break;
      }
    }
    if (!merged) distinct.push_back(candidate);
  }
  if (abort()) return result;
  if (distinct.empty()) {emit("rejected","insufficient_overlap");return result;}
  std::sort(distinct.begin(),distinct.end(),[](const auto&a,const auto&b){return a.score>b.score;});
  const auto best = distinct.front();
  result.saved_from_live = best.saved_from_live;
  result.fitness_m2 = best.fitness_m2;
  result.overlap = best.overlap;
  result.raw_overlap = best.raw_overlap;
  result.raw_fitness_m2 = best.raw_fitness_m2;
  result.score = best.score;
  result.runner_up_score = distinct.size()>1 ? distinct[1].score : 0.0;
  if (!best.accepted) {emit("rejected","insufficient_overlap");return result;}
  if (distinct.size()>1 && distinct[1].score >= best.score*0.70) {
    emit("rejected","ambiguous");return result;
  }
  result.accepted=true;
  emit("aligned");
  return result;
}

// ICP maps live camera_init into saved camera_init. Convert the saved map to
// the current navigation odom frame before the ROG map loader consumes it.
inline Eigen::Matrix4f odomFromSaved(const Eigen::Matrix4f &odom_from_live,
                                    const Eigen::Matrix4f &saved_from_live) {
  return odom_from_live * saved_from_live.inverse();
}

inline Eigen::Matrix4f liveFromSaved(const Eigen::Matrix4f &saved_from_live) {
  return saved_from_live.inverse();
}

struct PreparedMaps {
  pcl::PointCloud<pcl::PointXYZI> registered;
  pcl::PointCloud<pcl::PointXYZI> localization_prior;
};

inline PreparedMaps prepareMaps(const pcl::PointCloud<pcl::PointXYZI> &localization_reference,
                                const pcl::PointCloud<pcl::PointXYZI> &planning_map,
                                const Eigen::Matrix4f &odom_from_reference,
                                const Eigen::Matrix4f &saved_from_live) {
  PreparedMaps maps;
  pcl::transformPointCloud(planning_map, maps.registered, odom_from_reference);
  auto reference = localization_reference.makeShared();
  pcl::VoxelGrid<pcl::PointXYZI> voxel;
  voxel.setInputCloud(reference);
  voxel.setLeafSize(0.25f, 0.25f, 0.25f);
  pcl::PointCloud<pcl::PointXYZI> downsampled;
  voxel.filter(downsampled);
  pcl::transformPointCloud(downsampled, maps.localization_prior, liveFromSaved(saved_from_live));
  return maps;
}

inline bool aliasesExistingPath(const std::filesystem::path &input,
                                const std::filesystem::path &candidate) {
  return input.lexically_normal() == candidate.lexically_normal() ||
         (std::filesystem::exists(input) && std::filesystem::exists(candidate) &&
          std::filesystem::equivalent(input, candidate));
}

}  // namespace qdog_lidar_bridge
