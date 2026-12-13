// Map relocalization. A seed is an initial map-from-odom pose (x y z yaw).
// Coarse-to-fine GICP verifies it. Scan mode may try one Quatro guess only
// after every local seed has failed. No ROS and no motion commands.
#include <chrono>
#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <quatro/quatro_module.h>
#include <nano_gicp/nano_gicp.hpp>
#include <qdog_lidar_bridge/relocalization_context.hpp>
#include <qdog_lidar_bridge/relocalization_profile.hpp>

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
using Clock = std::chrono::steady_clock;
using qdog_lidar_bridge::RelocalizationProfile;

struct Seed {
  double x, y, z, yaw;
  std::string source;
  std::optional<double> alternate_yaw;
};

struct Match {
  Eigen::Matrix4f transform;
  double rms, overlap;
  size_t seed_index;
  std::string source;
  double crop_x, crop_y;
};

struct Prepared {
  Cloud::Ptr cloud;
  bool removed_slab = false;
};

Cloud::Ptr subsample(const Cloud::Ptr &input, size_t limit) {
  if (!input || input->size() <= limit) return input;
  auto sampled = Cloud::Ptr(new Cloud);
  sampled->reserve(limit);
  for (size_t i = 0; i < limit; ++i) sampled->push_back((*input)[i * input->size() / limit]);
  return sampled;
}

Cloud::Ptr voxelize(const Cloud::Ptr &input, float leaf, size_t limit) {
  auto result = Cloud::Ptr(new Cloud);
  if (!input || input->empty()) return result;
  pcl::VoxelGrid<Point> filter;
  filter.setInputCloud(input);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(*result);
  return subsample(result, limit);
}

Prepared structure_cloud(const Cloud::Ptr &input, bool remove_ceiling = true) {
  Prepared prepared;
  prepared.cloud.reset(new Cloud);
  if (!input) return prepared;
  Cloud::Ptr raised(new Cloud);
  raised->reserve(input->size());
  for (const auto &point : *input) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    if (point.z > 0.25f && point.z < 12.f) raised->push_back(point);
  }
  if (raised->size() < 150) return prepared;
  if (remove_ceiling) {
    constexpr int bins = 40;
    int histogram[bins] = {};
    for (const auto &point : *raised) {
      int bin = std::min(bins - 1, std::max(0, static_cast<int>(point.z / 0.2f)));
      histogram[bin] += 1;
    }
    int high_count = 0;
    for (int bin = 12; bin < bins; ++bin) high_count += histogram[bin];
    if (high_count >= 400) {
      int peak = 12;
      for (int bin = 13; bin < bins; ++bin) if (histogram[bin] > histogram[peak]) peak = bin;
      double below = 0.;
      for (int bin = 5; bin < 12; ++bin) below += histogram[bin];
      below /= 7.;
      const int tail = histogram[std::min(bins - 1, peak + 3)];
      if (below > 0. && histogram[peak] >= std::max(400.0, 2.2 * below) && tail <= 0.45 * histogram[peak]) {
        const float center = (static_cast<float>(peak) + 0.5f) * 0.2f;
        auto walls = Cloud::Ptr(new Cloud);
        walls->reserve(raised->size());
        for (const auto &point : *raised) {
          if (point.z < center - 0.4f) walls->push_back(point);
        }
        if (walls->size() >= 150) {
          prepared.cloud = walls;
          return prepared;
        }
      }
    }
  }
  double mean = 0.;
  for (const auto &point : *raised) mean += point.z;
  mean /= static_cast<double>(raised->size());
  double variance = 0.;
  for (const auto &point : *raised) {
    const double delta = point.z - mean;
    variance += delta * delta;
  }
  variance /= static_cast<double>(raised->size());
  if (std::sqrt(variance) < 0.12) {
    prepared.removed_slab = true;
    return prepared;
  }
  prepared.cloud = raised;
  return prepared;
}

Cloud::Ptr crop_xy(const Cloud::Ptr &input, float cx, float cy, float radius) {
  auto crop = Cloud::Ptr(new Cloud);
  if (!input) return crop;
  const float squared = radius * radius;
  crop->reserve(std::min<size_t>(input->size(), 20000));
  for (const auto &point : *input) {
    const float dx = point.x - cx, dy = point.y - cy;
    if (dx * dx + dy * dy < squared) crop->push_back(point);
  }
  return crop;
}

Eigen::Vector3f centroid(const Cloud::Ptr &cloud) {
  Eigen::Vector3f center = Eigen::Vector3f::Zero();
  if (!cloud || cloud->empty()) return center;
  for (const auto &point : *cloud) center += point.getVector3fMap();
  return center / static_cast<float>(cloud->size());
}

Eigen::Matrix4f pose_matrix(double x, double y, double z, double yaw) {
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform.block<3, 3>(0, 0) = Eigen::AngleAxisf(static_cast<float>(yaw), Eigen::Vector3f::UnitZ()).toRotationMatrix();
  transform(0, 3) = static_cast<float>(x);
  transform(1, 3) = static_cast<float>(y);
  transform(2, 3) = static_cast<float>(z);
  return transform;
}

Eigen::Matrix4f nudge_about(const Eigen::Matrix4f &transform, float extra, const Eigen::Vector3f &center) {
  if (std::abs(extra) < 1e-6f) return transform;
  Eigen::Matrix4f spin = Eigen::Matrix4f::Identity();
  spin.block<3, 3>(0, 0) = Eigen::AngleAxisf(extra, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  Eigen::Matrix4f shift = Eigen::Matrix4f::Identity();
  shift.block<3, 1>(0, 3) = center;
  Eigen::Matrix4f back = Eigen::Matrix4f::Identity();
  back.block<3, 1>(0, 3) = -center;
  return transform * shift * spin * back;
}

float crop_radius(const Cloud::Ptr &cloud, const RelocalizationProfile &scene) {
  const Eigen::Vector2f center = centroid(cloud).head<2>();
  std::vector<float> range;
  range.reserve(cloud->size());
  for (const auto &point : *cloud) range.push_back(std::hypot(point.x - center.x(), point.y - center.y()));
  const size_t index = range.size() * 9 / 10;
  std::nth_element(range.begin(), range.begin() + static_cast<std::ptrdiff_t>(index), range.end());
  return std::clamp(range[index] + scene.padding_m, scene.min_crop_m, scene.max_crop_m);
}

bool align_gicp(const Cloud::Ptr &source, const Cloud::Ptr &target, const Eigen::Matrix4f &guess,
                float max_distance, int iterations, Eigen::Matrix4f &result) {
  if (!source || !target || source->size() < 40 || target->size() < 40) return false;
  nano_gicp::NanoGICP<Point, Point> registration;
  registration.setNumThreads(2);
  registration.setCorrespondenceRandomness(10);
  registration.setMaxCorrespondenceDistance(max_distance);
  registration.setMaximumIterations(iterations);
  registration.setTransformationEpsilon(1e-3);
  registration.setEuclideanFitnessEpsilon(1e-3);
  registration.setRANSACIterations(3);
  registration.setRANSACOutlierRejectionThreshold(std::max(0.4f, max_distance * 0.5f));
  auto copy = Cloud::Ptr(new Cloud(*source));
  registration.setInputSource(copy);
  registration.calculateSourceCovariances();
  registration.setInputTarget(target);
  registration.calculateTargetCovariances();
  Cloud aligned;
  registration.align(aligned, guess);
  if (!registration.hasConverged()) return false;
  result = registration.getFinalTransformation();
  return result.allFinite();
}

struct CoarseScore {
  double overlap = 0., rms = 0.8;
  double rank() const { return overlap - 0.15 * rms; }
};

CoarseScore coarse_score(const Cloud::Ptr &source, const Cloud::Ptr &target, const Eigen::Matrix4f &transform) {
  if (!source || !target || source->empty() || target->empty()) return {};
  Cloud aligned;
  pcl::transformPointCloud(*source, aligned, transform);
  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  const size_t step = std::max<size_t>(1, aligned.size() / 500);
  size_t seen = 0, hit = 0;
  double squared_error = 0.;
  std::vector<int> id(1);
  std::vector<float> distance(1);
  for (size_t i = 0; i < aligned.size(); i += step) {
    ++seen;
    if (tree.nearestKSearch(aligned[i], 1, id, distance) == 1 && distance[0] < 0.8f * 0.8f) {
      ++hit;
      squared_error += distance[0];
    }
  }
  return {static_cast<double>(hit) / static_cast<double>(seen),
          hit ? std::sqrt(squared_error / static_cast<double>(hit)) : 0.8};
}

struct Score {
  double overlap = 0., rms = 1e9, spread = 0., major = 0.;
  double tilt = 0., z_offset = 0.;
  size_t hits = 0;
  bool upright = false;
  bool populated = false, covered = false, spread_ok = false;
  bool gates = false;
};

void apply_scene_gates(Score &score, size_t count, const std::string &scene, const std::string &profile) {
  const bool manual = profile == "manual";
  auto populated = [&](double ratio) {
    const size_t needed = std::max<size_t>(80, static_cast<size_t>(ratio * static_cast<double>(count)));
    return score.hits >= needed;
  };
  // Overlap is the share of this live cloud that lands on the local map crop.
  // A large saved map does not have to be covered by the scan.
  if (scene == "indoor") {
    score.populated = populated(manual ? 0.30 : 0.40);
    score.covered = score.overlap >= 0.40;
    score.spread_ok = score.spread >= (manual ? 0.35 : 0.8);
  } else if (scene == "outdoor") {
    const bool wide = !manual && score.spread >= 0.8;
    score.populated = populated(wide ? 0.40 : 0.25);
    score.covered = score.overlap >= (wide ? 0.40 : 0.30);
    score.spread_ok = wide || (score.spread >= 0.25 && (manual || score.major >= 3.0));
  }
  score.gates = count != 0 && score.upright && score.rms <= 0.16 &&
                score.populated && score.covered && score.spread_ok;
}

Score score_alignment(const Cloud::Ptr &source, const Cloud::Ptr &target, const Eigen::Matrix4f &transform,
                      const std::string &scene, const std::string &profile) {
  Score score;
  if (!source || !target || source->empty() || target->empty()) return score;
  const auto rotation = transform.block<3, 3>(0, 0);
  score.tilt = std::acos(std::max(-1.f, std::min(1.f, rotation(2, 2))));
  score.z_offset = transform(2, 3);
  score.upright = score.tilt <= 0.08f && std::abs(score.z_offset) <= 0.35f;
  Cloud aligned;
  pcl::transformPointCloud(*source, aligned, transform);
  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  std::vector<float> residual;
  std::vector<Eigen::Vector2f> plane;
  std::vector<int> id(1);
  std::vector<float> distance(1);
  residual.reserve(aligned.size());
  for (const auto &point : aligned) {
    if (tree.nearestKSearch(point, 1, id, distance) == 1 && distance[0] < 0.30f * 0.30f) {
      residual.push_back(std::sqrt(distance[0]));
      plane.emplace_back(point.x, point.y);
    }
  }
  score.hits = residual.size();
  score.overlap = static_cast<double>(score.hits) / static_cast<double>(aligned.size());
  if (!residual.empty()) {
    auto ordered = residual;
    std::sort(ordered.begin(), ordered.end());
    const size_t keep = std::max<size_t>(1, ordered.size() * 85 / 100);
    double sum = 0.;
    for (size_t i = 0; i < keep; ++i) sum += static_cast<double>(ordered[i]) * ordered[i];
    score.rms = std::sqrt(sum / static_cast<double>(keep));
    Eigen::Vector2f mean = Eigen::Vector2f::Zero();
    for (const auto &point : plane) mean += point;
    mean /= static_cast<float>(plane.size());
    Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
    for (const auto &point : plane) {
      const Eigen::Vector2f delta = point - mean;
      covariance += delta * delta.transpose();
    }
    covariance /= static_cast<float>(plane.size());
    const auto values = Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f>(covariance).eigenvalues();
    score.spread = std::sqrt(std::max(0.f, values[0]));
    score.major = std::sqrt(std::max(0.f, values[1]));
  }
  apply_scene_gates(score, aligned.size(), scene, profile);
  return score;
}

std::string clean_source(const std::string &source) {
  std::string cleaned;
  for (unsigned char character : source) {
    if (std::isalnum(character) || character == ':' || character == '_' || character == '-') cleaned.push_back(static_cast<char>(character));
    if (cleaned.size() >= 48) break;
  }
  return cleaned.empty() ? "unlabelled" : cleaned;
}

std::string source_group(const std::string &source) {
  return source.substr(0, source.find(':'));
}

int main(int argc, char **argv) {
  if (argc != 5 && argc != 6) return 2;
  const auto started = Clock::now();
  std::ofstream output(argv[4]);
  std::map<std::string, size_t> source_counts, source_attempts;
  std::vector<std::pair<double, double>> crops;
  std::vector<qdog_lidar_bridge::ContextCandidate> context_candidates;
  qdog_lidar_bridge::ContextSearchDiagnostics context_diagnostics;
  size_t attempts = 0, coarse_tried = 0, coarse_ok = 0, promoted = 0;
  size_t medium_tried = 0, medium_ok = 0, fine_tried = 0, fine_ok = 0, pose_ok = 0;
  size_t quatro_tried = 0, quatro_ok = 0;
  size_t live_input_points = 0, live_structure_points = 0, map_input_points = 0;
  size_t live_coarse_points = 0, live_medium_points = 0, live_fine_points = 0;
  size_t selected_for_refinement = 0;
  double coarse_ms = 0., medium_ms = 0., fine_ms = 0., quatro_ms = 0.;
  std::optional<double> best_coarse_overlap;
  std::optional<Score> best_fine;
  std::string mode = "scan", scene, profile, config_path;
  float radius = 0.f, context_radius = 0.f;
  bool time_budget_reached = false, trial_limit_reached = false;
  int trial_limit = 0, budget_ms = 0;
  Eigen::Vector3f origin = Eigen::Vector3f::Zero();
  bool has_origin = false;

  struct Probe {
    size_t seed_index;
    double yaw_offset, dx, dy;
    bool expanded;
    Eigen::Vector3f seed_robot_position, crop_center;
    float radius;
    size_t coarse_points = 0, medium_points = 0, fine_points = 0;
    std::optional<double> coarse_overlap;
    std::optional<Eigen::Vector3f> medium_center, fine_center;
    std::optional<Score> verification;
    const char *stage = "map_crop";
  };
  std::vector<Probe> probes;

  auto write_nullable = [&](const auto &value) {
    if (value && std::isfinite(*value)) output << *value;
    else output << "null";
  };
  auto write_xyz = [&](const Eigen::Vector3f &xyz) {
    output << '[' << xyz.x() << ',' << xyz.y() << ',' << xyz.z() << ']';
  };
  auto write_scene_parameters = [&]() {
    output << "\"profile\":\"" << profile << "\",\"crop_radius_m\":" << radius
           << ",\"context_radius_m\":" << context_radius;
  };
  auto write_counts = [&](const char *key, const std::map<std::string, size_t> &counts) {
    output << '"' << key << "\":{";
    bool comma = false;
    for (const auto &entry : counts) {
      if (comma) output << ',';
      comma = true;
      output << '"' << entry.first << "\":" << entry.second;
    }
    output << '}';
  };
  auto write_sources = [&]() {
    write_counts("candidate_sources", source_counts);
    output << ',';
    write_counts("candidate_source_attempts", source_attempts);
    output << ",\"crop_centers\":[";
    for (size_t i = 0; i < crops.size(); ++i) {
      if (i) output << ',';
      output << '[' << crops[i].first << ',' << crops[i].second << ']';
    }
    output << ']';
  };
  auto diagnostics = [&](const char *failure_stage) {
    const double elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    output << "\"diagnostics\":{\"attempts\":" << attempts << ",\"target_candidates\":" << coarse_tried
           << ",\"coarse_tried\":" << coarse_tried << ",\"coarse_ok\":" << coarse_ok
           << ",\"promoted_candidates\":" << promoted << ",\"selected_for_refinement\":" << selected_for_refinement
           << ",\"medium_tried\":" << medium_tried
           << ",\"medium_ok\":" << medium_ok << ",\"fine_tried\":" << fine_tried
           << ",\"fine_ok\":" << fine_ok << ",\"pose_within_limits\":" << pose_ok
           << ",\"quatro_tried\":" << quatro_tried << ",\"quatro_ok\":" << quatro_ok
           << ",\"budget_ms\":" << budget_ms << ",\"elapsed_ms\":" << elapsed_ms
           << ",\"coarse_align_ms\":" << coarse_ms << ",\"medium_align_ms\":" << medium_ms
           << ",\"fine_align_ms\":" << fine_ms << ",\"quatro_align_ms\":" << quatro_ms
           << ",\"live_input_points\":" << live_input_points << ",\"live_structure_points\":" << live_structure_points
           << ",\"live_coarse_points\":" << live_coarse_points << ",\"live_medium_points\":" << live_medium_points
           << ",\"live_fine_points\":" << live_fine_points << ",\"map_input_points\":" << map_input_points
           << ",\"hypothesis_trials\":" << probes.size() << ",\"max_coarse_trials\":" << trial_limit
           << ",\"time_budget_reached\":" << (time_budget_reached ? "true" : "false")
           << ",\"trial_limit_reached\":" << (trial_limit_reached ? "true" : "false")
           << ",\"failure_stage\":\"" << failure_stage << "\",\"mode\":\"" << mode
           << "\",\"scene\":\"" << scene << "\",\"best_coarse_overlap\":";
    write_nullable(best_coarse_overlap);
    output << ",\"best_fine_overlap\":";
    write_nullable(best_fine ? std::optional<double>(best_fine->overlap) : std::nullopt);
    output << ",\"best_fine_rms_m\":";
    write_nullable(best_fine && best_fine->hits ? std::optional<double>(best_fine->rms) : std::nullopt);
    output << ",\"best_fine_hits\":";
    write_nullable(best_fine ? std::optional<size_t>(best_fine->hits) : std::nullopt);
    output << ",\"best_overlap\":";
    write_nullable(best_fine ? std::optional<double>(best_fine->overlap) : best_coarse_overlap);
    output << ",\"best_rms_m\":";
    write_nullable(best_fine && best_fine->hits ? std::optional<double>(best_fine->rms) : std::nullopt);
    output << ",\"best_hits\":";
    write_nullable(best_fine ? std::optional<size_t>(best_fine->hits) : std::nullopt);
    output << ",\"origin\":";
    if (has_origin) write_xyz(origin);
    else output << "null";
    output << ",\"context\":{\"places\":" << context_diagnostics.places
           << ",\"query_bins\":" << context_diagnostics.query_bins
           << ",\"query_sectors\":" << context_diagnostics.query_sectors << ",\"candidates\":[";
    for (size_t i = 0; i < context_candidates.size(); ++i) {
      if (i) output << ',';
      const auto &candidate = context_candidates[i];
      output << "{\"index\":" << candidate.index << ",\"yaw\":" << candidate.yaw
             << ",\"full_score\":" << candidate.full_score << ",\"observed_score\":";
      write_nullable(candidate.observed_score);
      output << ",\"alternate_yaw\":";
      write_nullable(candidate.alternate_yaw);
      output << '}';
    }
    output << "]},\"hypotheses\":[";
    for (size_t i = 0; i < probes.size(); ++i) {
      if (i) output << ',';
      const auto &probe = probes[i];
      output << "{\"seed_index\":" << probe.seed_index << ",\"yaw_offset\":" << probe.yaw_offset
             << ",\"offset_xy\":[" << probe.dx << ',' << probe.dy << "]"
             << ",\"expanded\":" << (probe.expanded ? "true" : "false")
             << ",\"seed_robot_position\":";
      write_xyz(probe.seed_robot_position);
      output << ",\"target_center\":";
      write_xyz(probe.crop_center);
      output << ",\"medium_target_center\":";
      if (probe.medium_center) write_xyz(*probe.medium_center);
      else output << "null";
      output << ",\"refined_target_center\":";
      if (probe.fine_center) write_xyz(*probe.fine_center);
      else output << "null";
      output << ",\"crop_radius_m\":" << probe.radius << ",\"coarse_points\":" << probe.coarse_points
             << ",\"medium_points\":" << probe.medium_points << ",\"fine_points\":" << probe.fine_points
             << ",\"stage\":\"" << probe.stage << "\",\"coarse_overlap\":";
      write_nullable(probe.coarse_overlap);
      if (probe.verification) {
        const auto &score = *probe.verification;
        output << ",\"fine_overlap\":" << score.overlap << ",\"fine_hits\":" << score.hits
               << ",\"fine_rms_m\":";
        write_nullable(score.hits ? std::optional<double>(score.rms) : std::nullopt);
        output << ",\"xy_spread_m\":" << score.spread << ",\"xy_major_m\":" << score.major
               << ",\"tilt_rad\":" << score.tilt << ",\"z_offset_m\":" << score.z_offset
               << ",\"rejected_by\":[";
        const std::array<std::pair<bool, const char *>, 6> gates{{
          {score.tilt <= 0.08f, "tilt"}, {std::abs(score.z_offset) <= 0.35f, "height"},
          {score.rms <= 0.16, "rms"}, {score.populated, "inliers"}, {score.covered, "overlap"},
          {score.spread_ok, "xy_spread"},
        }};
        bool comma = false;
        for (const auto &gate : gates) {
          if (gate.first) continue;
          if (comma) output << ',';
          output << '"' << gate.second << '"';
          comma = true;
        }
        output << ']';
      }
      output << '}';
    }
    output << "],";
    write_scene_parameters();
    output << '}';
  };
  auto fail = [&](const char *reason, const char *stage) {
    output << std::setprecision(9) << "{\"accepted\":false,\"reason\":\"" << reason << "\",";
    diagnostics(stage);
    output << ',';
    write_scene_parameters();
    output << ',';
    write_sources();
    output << '}';
    return 0;
  };
  try {
    std::ifstream seed_file(argv[3]);
    std::string line;
    std::vector<Seed> seeds;
    while (std::getline(seed_file, line)) {
      std::istringstream row(line);
      std::string head;
      if (!(row >> head)) continue;
      if (head == "mode") {
        row >> mode;
        if (mode != "initial_pose" && mode != "tracking" && mode != "scan") mode = "scan";
        continue;
      }
      if (head == "scene") {
        std::string value;
        row >> value;
        if (value != "indoor" && value != "outdoor") return fail("scene_required", "configuration");
        scene = value;
        continue;
      }
      if (head == "origin") {
        float x, y, z = 0.f;
        if (!(row >> x >> y)) return fail("origin_invalid", "configuration");
        row >> std::ws;
        if (!row.eof() && !(row >> z)) return fail("origin_invalid", "configuration");
        origin = Eigen::Vector3f(x, y, z);
        if (!origin.allFinite()) return fail("origin_invalid", "configuration");
        has_origin = true;
        continue;
      }
      if (head == "config") {
        std::getline(row >> std::ws, config_path);
        if (config_path.empty()) return fail("registration_config_invalid", "configuration");
        continue;
      }
      if (head == "profile") {
        std::string value;
        row >> value;
        if (value == "manual" || value == "scan") profile = value;
        continue;
      }
      row.clear();
      row.str(line);
      double x, y, z, yaw;
      if (!(row >> x >> y >> z >> yaw) || !std::isfinite(x + y + z + yaw)) continue;
      std::string source;
      if (!(row >> source)) source = "unlabelled";
      seeds.push_back({x, y, z, yaw, clean_source(source), std::nullopt});
    }
    if (scene != "indoor" && scene != "outdoor") return fail("scene_required", "configuration");
    if (profile != "manual" && profile != "scan")
      profile = mode == "initial_pose" ? "manual" : "scan";

    RelocalizationProfile scene_parameters;
    try {
      scene_parameters = qdog_lidar_bridge::relocalization_profile(scene, mode, config_path);
    } catch (const std::exception &) {
      return fail("registration_config_invalid", "configuration");
    }
    const bool tracking = mode == "tracking";
    budget_ms = scene_parameters.budget_ms;
    trial_limit = scene_parameters.max_coarse_trials;
    const auto deadline = started + std::chrono::milliseconds(budget_ms);
    const auto coarse_deadline = tracking ? deadline :
        deadline - std::chrono::milliseconds(std::min(2000, budget_ms / 3));
    auto time_available = [&](const auto &limit) {
      if (Clock::now() < limit) return true;
      time_budget_reached = true;
      return false;
    };

    if (argc == 6) {
      if (mode != "scan" || !has_origin) return fail("descriptor_origin_required", "configuration");
      context_radius = scene_parameters.context_rings * 1.5f;
    }
    Cloud::Ptr live_raw(new Cloud), map_raw(new Cloud);
    if (pcl::io::loadPCDFile<Point>(argv[1], *live_raw) != 0 || live_raw->size() > 60000)
      return fail("input_invalid_or_over_budget", "live_cloud");
    live_input_points = live_raw->size();
    const Prepared live_prepared = structure_cloud(live_raw, scene_parameters.remove_ceiling);
    const auto &live = live_prepared.cloud;
    live_structure_points = live->size();
    if (live_prepared.removed_slab || live->size() < 150)
      return fail(live_prepared.removed_slab ? "insufficient_vertical_structure" : "insufficient_nonfloor_structure",
                  "live_structure");
    Eigen::Vector2f mean = Eigen::Vector2f::Zero();
    for (const auto &point : *live) mean += Eigen::Vector2f(point.x, point.y);
    mean /= static_cast<float>(live->size());
    Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
    for (const auto &point : *live) {
      const Eigen::Vector2f delta = Eigen::Vector2f(point.x, point.y) - mean;
      covariance += delta * delta.transpose();
    }
    covariance /= static_cast<float>(live->size());
    if (Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f>(covariance).eigenvalues()[0] < 0.04f)
      return fail("degenerate_scene", "live_structure");
    radius = crop_radius(live, scene_parameters);

    if (argc == 6) {
      // Existing v2 descriptors were all made with ceiling removal.
      const auto query = scene_parameters.remove_ceiling ? live : structure_cloud(live_raw).cloud;
      try {
        context_candidates = qdog_lidar_bridge::scan_context_candidates(
            *query, origin.x(), origin.y(), argv[5], scene_parameters.context_rings, context_diagnostics);
      } catch (const std::runtime_error &) {
        return fail("descriptor_bank_invalid", "scan_context");
      }
      for (const auto &candidate : context_candidates) {
        const double c = std::cos(candidate.yaw), s = std::sin(candidate.yaw);
        seeds.push_back({candidate.x - (c * origin.x() - s * origin.y()),
                         candidate.y - (s * origin.x() + c * origin.y()), 0., candidate.yaw,
                         "scan_context:" + std::to_string(candidate.index), candidate.alternate_yaw});
      }
      if (context_candidates.empty()) return fail("no_scan_context_candidate", "scan_context");
    }
    for (const auto &seed : seeds) ++source_counts[source_group(seed.source)];
    if (seeds.empty()) return fail("geometry_not_verified", "seed");
    if (pcl::io::loadPCDFile<Point>(argv[2], *map_raw) != 0 || map_raw->size() > 2000000)
      return fail("input_invalid_or_over_budget", "map_cloud");
    map_input_points = map_raw->size();

    const auto map_for_crop = tracking ? structure_cloud(map_raw, scene_parameters.remove_ceiling).cloud : map_raw;
    auto map_crop = [&](const Eigen::Vector3f &center, float crop_m) {
      auto crop = crop_xy(map_for_crop, center.x(), center.y(), crop_m);
      // In initialization, a ceiling peak elsewhere in the map must not filter
      // the local target. Tracking keeps its original map preparation.
      return tracking ? crop : structure_cloud(crop, scene_parameters.remove_ceiling).cloud;
    };
    const auto live_coarse = voxelize(live, scene_parameters.coarse_voxel_m, 1600);
    const auto live_medium = voxelize(live, scene_parameters.medium_voxel_m, 4000);
    const auto live_precise = voxelize(live, scene_parameters.fine_voxel_m, 5000);
    live_coarse_points = live_coarse->size();
    live_medium_points = live_medium->size();
    live_fine_points = live_medium->size();
    if (std::min({live_coarse_points, live_medium_points, live_fine_points}) < 40)
      return fail("geometry_not_verified", "live_voxels");
    const Eigen::Vector3f live_center = centroid(live_coarse);
    const Eigen::Vector3f pivot = has_origin ? origin : live_center;
    auto align_timed = [](const Cloud::Ptr &source, const Cloud::Ptr &target,
                          const Eigen::Matrix4f &guess, float distance, int iterations,
                          Eigen::Matrix4f &result, double &elapsed_ms) {
      const auto begin = Clock::now();
      const bool ok = align_gicp(source, target, guess, distance, iterations, result);
      elapsed_ms += std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
      return ok;
    };

    struct Proposal {
      Eigen::Matrix4f transform;
      CoarseScore score;
      size_t probe_index;
    };
    std::vector<Proposal> proposals;
    std::vector<Match> matches;
    const size_t seed_limit = std::min<size_t>(12, seeds.size());
    std::vector<bool> seed_tried(seed_limit);
    auto try_coarse = [&](size_t index, float yaw_offset, float dx, float dy, bool expanded) {
      if (probes.size() >= static_cast<size_t>(trial_limit)) {
        trial_limit_reached = true;
        return false;
      }
      if (!time_available(coarse_deadline)) return false;
      const auto &seed = seeds[index];
      if (!seed_tried[index]) {
        seed_tried[index] = true;
        ++attempts;
        ++source_attempts[source_group(seed.source)];
        crops.emplace_back(seed.x, seed.y);
      }
      Eigen::Matrix4f guess = nudge_about(pose_matrix(seed.x, seed.y, seed.z, seed.yaw), yaw_offset, pivot);
      guess.block<3, 1>(0, 3) += Eigen::Vector3f(dx, dy, 0.f);
      const Eigen::Vector3f center = (guess * live_center.homogeneous()).head<3>();
      const float crop_m = expanded ? std::min(scene_parameters.max_crop_m, radius + 4.f) : radius;
      probes.push_back({index, yaw_offset, dx, dy, expanded, (guess * pivot.homogeneous()).head<3>(),
                        center, crop_m});
      auto &probe = probes.back();
      auto target = voxelize(map_crop(center, crop_m), scene_parameters.coarse_voxel_m, 2500);
      probe.coarse_points = target->size();
      if (target->size() < 150) return true;
      probe.stage = "coarse";
      ++coarse_tried;
      Eigen::Matrix4f coarse = guess;
      const float search_m = expanded ? scene_parameters.expanded_distance_m : scene_parameters.coarse_distance_m;
      if (!align_timed(live_coarse, target, guess, search_m, 10, coarse, coarse_ms)) return true;
      ++coarse_ok;
      const CoarseScore score = coarse_score(live_coarse, target, coarse);
      probe.coarse_overlap = score.overlap;
      if (!best_coarse_overlap || score.overlap > *best_coarse_overlap) best_coarse_overlap = score.overlap;
      probe.stage = "coarse_screen";
      if (score.overlap >= 0.30) {
        probe.stage = "promoted";
        proposals.push_back({coarse, score, probes.size() - 1});
        ++promoted;
      }
      return true;
    };

    constexpr float deg6 = 0.104720f, deg10 = 0.17453293f;
    constexpr float deg20 = 0.34906585f, deg30 = 0.52359878f;
    for (size_t index = 0; index < seed_limit; ++index) {
      if (!try_coarse(index, 0.f, 0.f, 0.f, false)) break;
    }
    if (mode == "initial_pose") {
      for (const float yaw : {deg10, -deg10, deg20, -deg20, deg30, -deg30}) {
        if (!try_coarse(0, yaw, 0.f, 0.f, false)) break;
      }
      if (promoted < 2 || best_coarse_overlap.value_or(0.) < 0.75) {
        for (const float yaw : {0.f, deg20, -deg20, deg30, -deg30}) {
          if (!try_coarse(0, yaw, 0.f, 0.f, true)) break;
        }
        constexpr std::array<std::pair<float, float>, 4> shifts{{
            {0.6f, 0.f}, {-0.6f, 0.f}, {0.f, 0.6f}, {0.f, -0.6f}}};
        for (const auto &shift : shifts) {
          if (!try_coarse(0, 0.f, shift.first, shift.second, true)) break;
        }
      }
    } else if (mode == "scan") {
      for (size_t index = 0; index < seed_limit; ++index) {
        const auto &seed = seeds[index];
        if (seed.alternate_yaw &&
            !try_coarse(index, static_cast<float>(std::remainder(*seed.alternate_yaw - seed.yaw, 6.283185307179586)),
                        0.f, 0.f, false)) break;
      }
      for (const float yaw : {deg6, -deg6}) {
        for (size_t index = 0; index < seed_limit; ++index) {
          if (!try_coarse(index, yaw, 0.f, 0.f, false)) break;
        }
      }
    }

    auto different_pose = [&](const Eigen::Matrix4f &a, const Eigen::Matrix4f &b, float distance, float yaw) {
      const Eigen::Vector3f pa = (a * pivot.homogeneous()).head<3>();
      const Eigen::Vector3f pb = (b * pivot.homogeneous()).head<3>();
      const Eigen::Matrix4f delta = a.inverse() * b;
      return (pa - pb).norm() > distance || std::abs(std::atan2(delta(1, 0), delta(0, 0))) > yaw;
    };
    std::stable_sort(proposals.begin(), proposals.end(), [&](const Proposal &a, const Proposal &b) {
      return tracking ? a.score.overlap > b.score.overlap : a.score.rank() > b.score.rank();
    });
    std::vector<const Proposal *> selected;
    for (const auto &proposal : proposals) {
      const bool distinct = std::all_of(selected.begin(), selected.end(), [&](const Proposal *other) {
        return different_pose(proposal.transform, other->transform, 0.30f, 0.12f);
      });
      if (distinct) selected.push_back(&proposal);
      if (selected.size() == static_cast<size_t>(scene_parameters.fine_top_k)) break;
    }
    selected_for_refinement = selected.size();

    auto verify = [&](Probe &probe, const Eigen::Matrix4f &fine, const Cloud::Ptr &source,
                      const Cloud::Ptr &target) {
      const Score score = score_alignment(source, target, fine, scene, profile);
      probe.verification = score;
      if (!best_fine || score.overlap > best_fine->overlap ||
          (score.overlap == best_fine->overlap && score.rms < best_fine->rms)) best_fine = score;
      probe.stage = "verification";
      if (!score.gates) return;
      ++pose_ok;
      probe.stage = "verified";
      const auto &seed = seeds[probe.seed_index];
      matches.push_back({fine, score.rms, score.overlap, probe.seed_index, seed.source, seed.x, seed.y});
    };
    for (const auto *proposal : selected) {
      if (!time_available(deadline)) break;
      auto &probe = probes[proposal->probe_index];
      const Eigen::Vector3f medium_center = tracking ? probe.crop_center :
          (proposal->transform * live_center.homogeneous()).head<3>().eval();
      probe.medium_center = medium_center;
      auto target_medium = voxelize(map_crop(medium_center, probe.radius), scene_parameters.medium_voxel_m, 8000);
      probe.medium_points = target_medium->size();
      probe.stage = "refine_crop";
      if (target_medium->size() < 150) continue;
      Eigen::Matrix4f medium = proposal->transform;
      ++medium_tried;
      if (align_timed(live_medium, target_medium, proposal->transform, scene_parameters.medium_distance_m,
                      12, medium, medium_ms))
        ++medium_ok;
      if (!time_available(deadline)) break;
      const Eigen::Vector3f fine_center = tracking ? medium_center : (medium * live_center.homogeneous()).head<3>().eval();
      probe.fine_center = fine_center;
      auto fine_target = tracking ? target_medium :
          voxelize(map_crop(fine_center, probe.radius), scene_parameters.medium_voxel_m, 8000);
      probe.fine_points = fine_target->size();
      if (fine_target->size() < 150) continue;
      probe.stage = "fine";
      ++fine_tried;
      Eigen::Matrix4f fine = medium;
      if (!align_timed(live_medium, fine_target, medium, scene_parameters.fine_distance_m, 18, fine, fine_ms)) continue;
      ++fine_ok;
      verify(probe, fine, live_medium, fine_target);
    }

    if (matches.empty() && mode == "scan" && !probes.empty() &&
        Clock::now() + std::chrono::milliseconds(1500) < deadline) {
      // Keep the existing single Quatro fallback on the first Scan Context place.
      auto &probe = probes.front();
      auto target = voxelize(map_crop(probe.crop_center, radius), scene_parameters.medium_voxel_m, 2500);
      auto quatro_live = subsample(live_medium, 2500);
      if (target->size() >= 150 && quatro_live->size() >= 150) {
        ++quatro_tried;
        quatro<Point> global(0.5, 0.8, 0.25, 1.4, 0.0001, 30, false, true, 30.0, 250);
        bool valid = false;
        const auto begin = Clock::now();
        const Eigen::Matrix4d coarse_tf = global.align(*quatro_live, *target, valid);
        quatro_ms += std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        if (valid && coarse_tf.allFinite()) {
          ++quatro_ok;
          if (time_available(deadline)) {
            Eigen::Matrix4f fine = coarse_tf.cast<float>();
            const Eigen::Vector3f recenter = (fine * live_center.homogeneous()).head<3>();
            probe.fine_center = recenter;
            auto fine_target = voxelize(map_crop(recenter, radius), scene_parameters.medium_voxel_m, 8000);
            probe.fine_points = fine_target->size();
            if (fine_target->size() >= 150) {
              ++fine_tried;
              probe.stage = "quatro_fine";
              if (align_timed(live_medium, fine_target, fine, scene_parameters.fine_distance_m, 18, fine, fine_ms)) {
                ++fine_ok;
                verify(probe, fine, live_medium, fine_target);
              }
            }
          }
        }
      }
    }

    if (matches.empty()) {
      if (time_budget_reached || Clock::now() >= deadline) return fail("registration_budget_exceeded", "budget");
      const char *stage = !coarse_tried ? "map_crop" : !coarse_ok ? "coarse" : !promoted ? "coarse_screen" :
                          !fine_tried ? "refine_crop" : !fine_ok ? "fine" : "verification";
      return fail("geometry_not_verified", stage);
    }
    std::sort(matches.begin(), matches.end(), [](const Match &a, const Match &b) {
      return a.rms + (1. - a.overlap) * 0.1 < b.rms + (1. - b.overlap) * 0.1;
    });
    auto best = matches.front();
    for (size_t i = 1; i < matches.size(); ++i) {
      const auto &other = matches[i];
      if (different_pose(best.transform, other.transform, 0.60f, 0.175f) &&
          other.rms < best.rms + 0.025 && other.overlap > best.overlap - 0.08)
        return fail("ambiguous_geometry", "ambiguity");
    }
    if (Clock::now() < deadline) {
      // Match acceptance is scored at the original verification resolution.
      // A finer point cloud may improve an already verified pose.
      const Eigen::Vector3f center = centroid(live_medium);
      const Eigen::Vector3f placed = (best.transform * center.homogeneous()).head<3>();
      auto precise_target = voxelize(map_crop(placed, radius), scene_parameters.fine_voxel_m, 12000);
      Eigen::Matrix4f precise = best.transform;
      if (align_gicp(live_precise, precise_target, best.transform, 0.30f, 15, precise)) {
        const Score score = score_alignment(live_precise, precise_target, precise, scene, profile);
        if (score.gates) {
          best.transform = precise;
          best.rms = score.rms;
          best.overlap = score.overlap;
        }
      }
    }

    const double match_s = std::chrono::duration<double>(Clock::now() - started).count();
    output << std::setprecision(9) << "{\"accepted\":true,\"reason\":\"geometry_verified\",\"rms_m\":" << best.rms
           << ",\"overlap\":" << best.overlap << ",\"source_points\":" << live_medium->size()
           << ",\"attempts\":" << attempts << ",\"scene\":\"" << scene
           << "\",\"candidate_source\":\"" << best.source
           << "\",\"candidate_index\":" << best.seed_index << ",\"crop_center\":[" << best.crop_x << ','
           << best.crop_y << "],\"match_s\":" << match_s << ",\"mode\":\"" << mode << "\",";
    write_scene_parameters();
    output << ',';
    write_sources();
    output << ',';
    diagnostics("");
    output << ",\"transform\":[";
    for (int row = 0; row < 4; ++row)
      for (int column = 0; column < 4; ++column) {
        if (row || column) output << ',';
        output << best.transform(row, column);
      }
    output << "]}";
    return 0;
  } catch (const std::exception &) {
    return fail("registration_error_or_timeout", "internal");
  }
}
