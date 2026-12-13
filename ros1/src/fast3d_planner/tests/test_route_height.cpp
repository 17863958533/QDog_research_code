#include <fast3d_planner/route_height.hpp>
#include <gtest/gtest.h>

TEST(RouteHeight, LegacyFlatFreeCenterRemainsUnchanged) {
  EXPECT_DOUBLE_EQ(fast3d::publishedRouteHeight(.35,.10,false),.35);
  EXPECT_DOUBLE_EQ(fast3d::standingStartFromBody(.5151,0),.5151);
}

TEST(RouteHeight, TerrainSupportAndEgoLiftPreserveTheSamePhysicalBodyReference) {
  const double standing=.35,resolution=.10;
  const double support=fast3d::publishedRouteHeight(standing,resolution,true);
  EXPECT_NEAR(support,.25,1e-12);
  EXPECT_NEAR(support+.52,standing+.42,1e-12);
}

TEST(RouteHeight, ActualBodyTransformSeedsStandingSurfaceNotBodyAltitude) {
  EXPECT_NEAR(fast3d::standingStartFromBody(.5151,.42),.0951,1e-12);
}

TEST(RouteHeight, FloorOnlyOctomapIncludesExactlyOneStandingLayerAboveMeasuredReturns) {
  constexpr double voxel = .10;
  const double occupied_top = .10;
  const double standing_top = fast3d::standingUpperBound(occupied_top, voxel);
  EXPECT_LE(.15, standing_top);
  EXPECT_GT(.25, standing_top);
  EXPECT_NEAR(fast3d::standingUpperBound(-.10, voxel), 0.0, 1e-12);
}

TEST(RouteHeight, DepressionsPreserveNegativeMeasuredElevation) {
  const double standing=-.05;
  EXPECT_NEAR(fast3d::publishedRouteHeight(standing,.10,true),-.15,1e-12);
  EXPECT_NEAR(fast3d::publishedRouteHeight(standing,.10,true)+.52,standing+.42,1e-12);
}

int main(int argc,char **argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
