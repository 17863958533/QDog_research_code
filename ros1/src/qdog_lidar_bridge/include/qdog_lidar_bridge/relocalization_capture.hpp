#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <string>

#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace qdog_lidar_bridge {
namespace relocation_capture {

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kHeadingBins = 24;
constexpr std::size_t kPointsPerBin = 2500;
constexpr std::size_t kInitialPosePoints = 12000;
constexpr std::size_t kMaxPoints = kHeadingBins * kPointsPerBin;

struct TimedPose {
  double stamp;
  Eigen::Matrix4f pose;
};

// Never pair a scan with the latest callback pose: scans and odometry arrive
// independently. Interpolate the base pose at this scan's own timestamp.
inline bool poseAt(const std::deque<TimedPose> &history, double stamp, Eigen::Matrix4f &pose) {
  if (history.empty() || stamp < history.front().stamp || stamp > history.back().stamp) return false;
  const auto after = std::lower_bound(history.begin(), history.end(), stamp,
      [](const TimedPose &entry, double time) { return entry.stamp < time; });
  if (after == history.end()) return false;
  if (after == history.begin() || std::abs(after->stamp - stamp) < 1e-7) {
    pose = after->pose;
    return true;
  }
  const auto before = std::prev(after);
  const float ratio = static_cast<float>((stamp - before->stamp) / (after->stamp - before->stamp));
  const Eigen::Quaternionf qa(before->pose.block<3, 3>(0, 0));
  const Eigen::Quaternionf qb(after->pose.block<3, 3>(0, 0));
  pose = Eigen::Matrix4f::Identity();
  pose.block<3, 3>(0, 0) = qa.slerp(ratio, qb).normalized().toRotationMatrix();
  pose.block<3, 1>(0, 3) = (1.f - ratio) * before->pose.block<3, 1>(0, 3) +
                         ratio * after->pose.block<3, 1>(0, 3);
  return true;
}

inline Cloud spatialSample(const Cloud &input, float leaf, std::size_t limit) {
  Cloud::Ptr finite(new Cloud);
  finite->reserve(std::min(input.size(), kMaxPoints));
  const std::size_t stride = std::max<std::size_t>(1, (input.size() + kMaxPoints - 1) / kMaxPoints);
  for (std::size_t i = 0; i < input.size(); i += stride) {
    const auto &p = input[i];
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) finite->push_back(p);
  }
  Cloud voxels;
  if (finite->empty()) return voxels;
  pcl::VoxelGrid<Point> filter;
  filter.setInputCloud(finite);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(voxels);
  if (voxels.size() <= limit) return voxels;
  Cloud sampled;
  sampled.reserve(limit);
  for (std::size_t i = 0; i < limit; ++i) sampled.push_back(voxels[i * voxels.size() / limit]);
  return sampled;
}

// A capture is a collection of viewpoints, not a sliding time window. The
// tracking window belongs to the caller and cannot evict these first views.
class CaptureWindow {
 public:
  void start(const std::string &mode, float leaf) {
    mode_ = mode;
    leaf_ = leaf;
    for (auto &bucket : buckets_) bucket.clear();
    snapshot_.clear();
    frames_ = 0;
    stamp_ = 0.;
    swept_ = min_yaw_ = max_yaw_ = 0.;
    start_yaw_ = last_yaw_ = 0.;
    finish_at_ = -1.;
    finish_stamp_ = 0.;
    frozen_ = false;
    pose_ = Eigen::Matrix4f::Identity();
    reference_pose_ = pose_;
  }

  bool add(const Cloud &cloud, const Eigen::Matrix4f &pose, double stamp) {
    if (frozen_ || cloud.empty() || (frames_ && stamp <= stamp_)) return false;
    const std::size_t per_view_limit = mode_ == "initial_pose" ? kInitialPosePoints : kPointsPerBin;
    auto sampled = spatialSample(cloud, leaf_, per_view_limit);
    if (sampled.empty()) return false;
    const double yaw = std::atan2(pose(1, 0), pose(0, 0));
    if (!frames_) {
      start_yaw_ = last_yaw_ = yaw;
      reference_pose_ = pose;
    }
    swept_ += std::atan2(std::sin(yaw - last_yaw_), std::cos(yaw - last_yaw_));
    last_yaw_ = yaw;
    min_yaw_ = std::min(min_yaw_, swept_);
    max_yaw_ = std::max(max_yaw_, swept_);
    const int unwrapped_bin = static_cast<int>(std::floor(swept_ / (2. * kPi / kHeadingBins) + 1e-6));
    const std::size_t bin = mode_ == "initial_pose" ? 0 :
        (unwrapped_bin % static_cast<int>(kHeadingBins) + kHeadingBins) % kHeadingBins;
    auto &bucket = buckets_[bin];
    if (bucket.empty()) bucket = std::move(sampled);
    else {
      sampled += bucket;
      bucket = spatialSample(sampled, leaf_, per_view_limit);
    }
    pose_ = pose;
    stamp_ = stamp;
    ++frames_;
    return true;
  }

  bool ready(double elapsed) const {
    if (frames_ < 3 || elapsed < 3.) return false;
    return mode_ == "initial_pose" || (coverageDegrees() >= 270. - 1e-3 && occupiedBins() >= 18);
  }

  bool requestFinish(double elapsed) {
    if (frozen_ || finish_at_ >= 0.) return true;
    if (!ready(elapsed)) return false;
    finish_at_ = elapsed;
    finish_stamp_ = stamp_;
    return true;
  }

  bool shouldFreeze(double elapsed) const {
    if (frozen_) return false;
    if (mode_ == "initial_pose") return ready(elapsed);
    return finish_at_ >= 0. && elapsed - finish_at_ >= .5 && stamp_ > finish_stamp_;
  }

  const Cloud &freeze() {
    if (!frozen_) {
      Cloud joined;
      joined.reserve(pointCount());
      for (const auto &bucket : buckets_) joined += bucket;
      snapshot_ = spatialSample(joined, leaf_, kMaxPoints);
      frozen_ = true;
    }
    return snapshot_;
  }

  std::size_t occupiedBins() const {
    return std::count_if(buckets_.begin(), buckets_.end(), [](const Cloud &bucket) { return !bucket.empty(); });
  }
  std::size_t pointCount() const {
    std::size_t count = 0;
    for (const auto &bucket : buckets_) count += bucket.size();
    return count;
  }
  double coverageDegrees() const { return (max_yaw_ - min_yaw_) * 180. / kPi; }
  std::size_t frames() const { return frames_; }
  double stamp() const { return stamp_; }
  bool frozen() const { return frozen_; }
  bool finishing() const { return finish_at_ >= 0.; }
  const Eigen::Matrix4f &pose() const { return pose_; }
  const Eigen::Matrix4f &referencePose() const { return reference_pose_; }
  const Cloud &bucket(std::size_t index) const { return buckets_.at(index); }

 private:
  std::array<Cloud, kHeadingBins> buckets_;
  Cloud snapshot_;
  std::string mode_;
  float leaf_ = .15f;
  std::size_t frames_ = 0;
  double stamp_ = 0., start_yaw_ = 0., last_yaw_ = 0., swept_ = 0.;
  double min_yaw_ = 0., max_yaw_ = 0., finish_at_ = -1., finish_stamp_ = 0.;
  bool frozen_ = false;
  Eigen::Matrix4f pose_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f reference_pose_ = Eigen::Matrix4f::Identity();
};

}  // namespace relocation_capture
}  // namespace qdog_lidar_bridge
