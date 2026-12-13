#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "sim_adapter_core.hpp"

namespace
{
qdog::AdapterParams testParams()
{
  qdog::AdapterParams params;
  params.ground_voxel = 0.08;
  params.ground_snap_z = 0.0;
  params.ground_flat_max_z = 0.055;
  params.ground_flat_spread = 0.04;
  params.ground_clip_low = -0.03;
  params.flat_ground_mode = true;
  return params;
}

TEST(SimAdapter, BodyMaskKeepsFloorAndObstacles)
{
  const double pose[4] = {0.0, 0.0, 0.52, 0.0};
  const qdog::Vec3 body[] = {
    {-0.62, 0.30, 0.24}, {0.31, -0.40, 0.25}, {0.55, 0.0, 0.66}, {0.30, 0.38, 0.07}};
  for (const auto & point : body)
    EXPECT_FALSE(qdog::SimAdapterCore::keepPoint(point.x, point.y, point.z, pose[0], pose[1], pose[2], pose[3]));
  const qdog::Vec3 world[] = {
    {0.2, 0.2, 0.02}, {0.2, 0.2, 0.055}, {0.95, 0.0, 0.5}, {0.4, 0.6, 0.5}, {0.2, 0.0, 1.35}};
  for (const auto & point : world)
    EXPECT_TRUE(qdog::SimAdapterCore::keepPoint(point.x, point.y, point.z, pose[0], pose[1], pose[2], pose[3]));
}

TEST(SimAdapter, FlatFloorKeepsObjectHeights)
{
  qdog::SimAdapterCore core(testParams());
  std::vector<qdog::Vec3> points;
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y) {
      const double px = x / 2.0;
      const double py = y / 2.0;
      points.push_back({px, py, 0.06 + 0.002 * px - 0.001 * py});
    }
  const qdog::Vec3 pad{3.2, 1.8, 0.06 + 0.002 * 3.2 - 0.001 * 1.8 + 0.12};
  const qdog::Vec3 box{3.3, 1.9, 0.06 + 0.002 * 3.3 - 0.001 * 1.9 + 0.30};
  points.push_back(pad);
  points.push_back(box);
  const auto corrected = core.normalizeFlatFloor(points, 0.0, 0.0, 0.58);
  ASSERT_EQ(corrected.points.size(), points.size());
  double floor_max = 0.0;
  for (std::size_t i = 0; i + 2 < corrected.points.size(); ++i)
    floor_max = std::max(floor_max, std::abs(corrected.points[i].z));
  EXPECT_LT(floor_max, 0.005);
  EXPECT_NEAR(corrected.points[corrected.points.size() - 2].z, 0.12, 0.005);
  EXPECT_NEAR(corrected.points.back().z, 0.30, 0.005);
  std::vector<qdog::Vec3> floor(corrected.points.begin(), corrected.points.end() - 2);
  const auto snapped = core.refineGround(floor);
  ASSERT_EQ(snapped.size(), floor.size());
  for (const auto & point : snapped) EXPECT_DOUBLE_EQ(point.z, 0.0);
}

TEST(SimAdapter, LowPadWithoutFloorIsLeftAlone)
{
  qdog::SimAdapterCore core(testParams());
  std::vector<qdog::Vec3> pad;
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y)
      pad.push_back({x / 2.0, y / 2.0, 0.12});
  const auto out = core.normalizeFlatFloor(pad, 0.0, 0.0, 0.58);
  EXPECT_EQ(out.skip, qdog::FloorSkip::Insufficient);
  EXPECT_FALSE(core.floorPlane().has_value());
  ASSERT_EQ(out.points.size(), pad.size());
  EXPECT_DOUBLE_EQ(out.points.front().z, 0.12);
}

TEST(SimAdapter, NarrowFloorAndTerrainModeStayPut)
{
  qdog::SimAdapterCore core(testParams());
  std::vector<qdog::Vec3> narrow;
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y)
      narrow.push_back({x / 100.0, y / 100.0, 0.06});
  auto out = core.normalizeFlatFloor(narrow, 0.0, 0.0, 0.58);
  EXPECT_NE(out.skip, qdog::FloorSkip::Applied);
  EXPECT_FALSE(core.floorPlane().has_value());
  EXPECT_DOUBLE_EQ(out.points.front().z, 0.06);

  auto params = testParams();
  params.flat_ground_mode = false;
  qdog::SimAdapterCore terrain(params);
  std::vector<qdog::Vec3> broad;
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y)
      broad.push_back({x / 2.0, y / 2.0, 0.06});
  out = terrain.normalizeFlatFloor(broad, 0.0, 0.0, 0.58);
  EXPECT_EQ(out.skip, qdog::FloorSkip::None);
  EXPECT_DOUBLE_EQ(out.points.front().z, 0.06);
}

TEST(SimAdapter, ZeroVoxelDoesNotDropPoints)
{
  qdog::AdapterParams params = testParams();
  params.ground_voxel = 0.0;
  qdog::SimAdapterCore core(params);
  const std::vector<qdog::Vec3> points{{0, 0, 0.2}, {0.01, 0, 0.2}, {1, 0, 0.5}};
  EXPECT_EQ(core.dedupeVoxels(points).size(), points.size());
  EXPECT_EQ(core.refineGround(points).size(), points.size());
}

TEST(SimAdapter, StaleCloudIsNotMerged)
{
  const std::vector<qdog::CloudStamp> clouds{{9.0, true}};
  double newest = 0.0;
  const auto selected = qdog::SimAdapterCore::cloudsToMerge(10.0, 0.0, 0.35, 0.15, clouds, newest);
  EXPECT_TRUE(selected.empty());
}

TEST(SimAdapter, FreshCloudIsPublishedOnce)
{
  const std::vector<qdog::CloudStamp> clouds{{9.9, true}, {9.85, true}};
  double newest = 0.0;
  auto selected = qdog::SimAdapterCore::cloudsToMerge(10.0, 0.0, 0.35, 0.15, clouds, newest);
  ASSERT_EQ(selected.size(), 2u);
  EXPECT_DOUBLE_EQ(newest, 9.9);
  selected = qdog::SimAdapterCore::cloudsToMerge(10.0, newest, 0.35, 0.15, clouds, newest);
  EXPECT_TRUE(selected.empty());
}

TEST(SimAdapter, TwoDimensionalGoalDropsHeight)
{
  qdog::GoalPose pose;
  pose.x = 5.0;
  pose.y = 1.0;
  pose.z = 1.0;
  pose.orientation.w = 1.0;
  const auto goal = qdog::finishGlobalGoal(pose, true, 10.0);
  EXPECT_DOUBLE_EQ(goal.z, 0.0);
  EXPECT_DOUBLE_EQ(goal.x, 5.0);
  EXPECT_EQ(goal.frame_id, "odom");
}

TEST(SimAdapter, MeasuredSurfaceHeightIsKept)
{
  qdog::GoalPose pose;
  pose.x = 5.0;
  pose.y = 1.0;
  pose.z = 0.03;
  pose.orientation.w = 1.0;
  const auto goal = qdog::finishGlobalGoal(pose, false, 10.0);
  EXPECT_DOUBLE_EQ(goal.z, 0.03);
  EXPECT_DOUBLE_EQ(goal.x, 5.0);
}
}  // namespace
