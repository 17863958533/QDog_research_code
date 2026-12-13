#include <fast3d_planner/patrol_progress.hpp>
#include <gtest/gtest.h>

TEST(PatrolProgress, CrossesIntermediateGatesInOrder)
{
  fast3d::PatrolProgress progress;
  progress.begin({{0,0},{1,0},{2,0},{3,0}}, {0,0});
  for (int i = 1; i < 10; ++i) {
    progress.update({i * 0.1, 0});
    EXPECT_FALSE(progress.crossed(1, 0.30));
  }
  EXPECT_NEAR(progress.update({1.04,0}), 1.04, 1e-6);
  EXPECT_TRUE(progress.crossed(1, 0.30));
  EXPECT_FALSE(progress.crossed(2, 0.30));
  for (int i = 11; i < 20; ++i) progress.update({i * 0.1, 0});
  progress.update({2.04,0});
  EXPECT_TRUE(progress.crossed(2, 0.30));
}

TEST(PatrolProgress, RoundedTurnStillCrossesTheWaypointGate)
{
  fast3d::PatrolProgress progress;
  progress.begin({{0,0},{1,0},{1,1}}, {0,0});
  progress.update({0.4,0.0});
  progress.update({0.8,0.08});
  EXPECT_FALSE(progress.crossed(1, 0.30));
  progress.update({0.94,0.20});
  EXPECT_TRUE(progress.crossed(1, 0.30));
}

TEST(PatrolProgress, TangentialArcCrossingMustActuallyApproachTheWaypoint)
{
  fast3d::PatrolProgress near, far;
  const std::vector<fast3d::PatrolPoint> corner{{0,0},{1,0},{1,1}};
  near.begin(corner, {0,0});
  near.update({0.70,-0.15});
  EXPECT_FALSE(near.crossed(1, 0.30));
  near.update({1.03,-0.15});
  EXPECT_TRUE(near.crossed(1, 0.30));

  far.begin(corner, {0,0});
  far.update({0.70,-0.39});
  far.update({1.03,-0.39});
  EXPECT_FALSE(far.crossed(1, 0.30));
}

TEST(PatrolProgress, SpatiallyNearbyLoopDoesNotSkipEarlierSegments)
{
  fast3d::PatrolProgress progress;
  progress.begin({{0,0},{1,0},{1,1},{0,1},{0,0},{0,-1}}, {0,0});
  EXPECT_LT(progress.update({0.01,-0.04}), 0.30);
  EXPECT_FALSE(progress.crossed(4, 0.30));
  progress.update({0.55,0.35});
  progress.update({1.07,0.35});
  EXPECT_FALSE(progress.crossed(1, 0.30));
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
