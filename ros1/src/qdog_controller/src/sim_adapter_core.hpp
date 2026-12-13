#pragma once

#include <array>
#include <optional>
#include <vector>

#include "qdog_types.hpp"

namespace qdog
{

struct AdapterParams
{
  double ground_voxel{0.1};
  double ground_snap_z{0.0};
  double ground_flat_max_z{0.055};
  double ground_flat_spread{0.04};
  double ground_clip_low{-0.03};
  bool flat_ground_mode{true};
  double max_cloud_age{0.35};
  double max_cloud_skew{0.15};
};

enum class FloorSkip
{
  None,
  Applied,
  Insufficient,
  NoDominant,
  NoArea,
  Implausible
};

struct FloorResult
{
  std::vector<Vec3> points;
  FloorSkip skip{FloorSkip::None};
};

struct CloudStamp
{
  double stamp{0};
  bool valid{false};
};

class SimAdapterCore
{
public:
  explicit SimAdapterCore(AdapterParams params = {});

  const AdapterParams & params() const { return params_; }
  const std::optional<std::array<double, 3>> & floorPlane() const { return floor_plane_; }

  static bool keepPoint(double x, double y, double z, double ox, double oy, double oz, double yaw);
  std::vector<Vec3> refineGround(const std::vector<Vec3> & points) const;
  FloorResult normalizeFlatFloor(const std::vector<Vec3> & points, double bx, double by, double bz);
  std::vector<Vec3> dedupeVoxels(const std::vector<Vec3> & points) const;

  static bool cloudIsFresh(double now, double stamp, double max_age);
  static std::vector<std::size_t> cloudsToMerge(
    double now, double last_published_stamp, double max_age, double max_skew,
    const std::vector<CloudStamp> & clouds, double & newest_stamp);

private:
  AdapterParams params_;
  std::optional<std::array<double, 3>> floor_plane_;
};

struct GoalPose
{
  std::string frame_id;
  double x{0};
  double y{0};
  double z{0};
  Quat orientation{};
};

// is_2d is an explicit plane request. A measured surface height is kept.
GoalPose finishGlobalGoal(const GoalPose & in_odom, bool is_2d, double stamp);

}  // namespace qdog
