#include <fast3d_planner/terrain_clearance.hpp>
#include <gtest/gtest.h>

namespace {
struct Cell {int x,y,z;bool operator==(const Cell &b)const{return x==b.x && y==b.y && z==b.z;}};
struct Hash {size_t operator()(Cell c)const{return (c.x*73856093u)^(c.y*19349663u)^(c.z*83492791u);}};
using Cells=std::unordered_set<Cell,Hash>;
Cells floor() {
  Cells out;for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y)out.insert({x,y,0});return out;
}
auto makeGuard(const Cells &occupied) {return fast3d::TerrainClearance<Cell,Hash>(occupied,.1,.67,1.25,.12,.35);}

TEST(TerrainClearance, FlatObservedGroundIsNotAnObstacle) {
  const auto occupied=floor();auto guard=makeGuard(occupied);
  EXPECT_TRUE(guard.clear({0,0,1}));EXPECT_TRUE(guard.clear({1,1,1}));
  EXPECT_EQ(guard.cachedPlanes(),1u);EXPECT_EQ(guard.fittedPlanes(),1u);
}

TEST(TerrainClearance, FourDegreeMeasuredRampRemainsPassable) {
  Cells occupied;
  for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y)
    occupied.insert({x,y,static_cast<int>(std::floor(.075*(x+.5)))});
  auto guard=makeGuard(occupied);
  for(int x=-10;x<=10;++x) {
    const int z=static_cast<int>(std::floor(.075*(x+.5)));
    EXPECT_TRUE(guard.clear({x,0,z+1}))<<"ramp x="<<x;
  }
}

TEST(TerrainClearance, TenCentimeterUndulationsAndLowStepRemainGround) {
  Cells waves,steps;
  for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y) {
    const double elevation=.10*std::sin(.08*x)*std::cos(.08*y);
    waves.insert({x,y,static_cast<int>(std::floor(elevation/.1))});
    steps.insert({x,y,x<0?0:1});
    if(x==0)steps.insert({x,y,0}); // actual 10cm vertical face remains allowed
  }
  auto wave_guard=makeGuard(waves),step_guard=makeGuard(steps);
  for(int x=-8;x<=8;++x) {
    const int z=static_cast<int>(std::floor(.10*std::sin(.08*x)/.1));
    EXPECT_TRUE(wave_guard.clear({x,0,z+1}))<<"wave x="<<x;
    EXPECT_TRUE(step_guard.clear({x,0,(x<0?0:1)+1}))<<"step x="<<x;
  }
}

TEST(TerrainClearance, FullBodyRadiusRejectsTallBoxBesideCenterline) {
  auto occupied=floor();
  for(int x=5;x<=10;++x)for(int y=-4;y<=4;++y)for(int z=1;z<=5;++z)occupied.insert({x,y,z});
  auto guard=makeGuard(occupied);
  EXPECT_FALSE(guard.clear({0,0,1}));
  EXPECT_TRUE(guard.clear({-5,0,1}));
}

TEST(TerrainClearance, ThinPostAndRoofCannotBeFittedAwayAsGround) {
  auto post=floor(),roof=floor();
  for(int z=1;z<=10;++z)post.insert({7,0,z});
  roof.erase({6,0,0});roof.insert({6,0,8});
  auto post_guard=makeGuard(post),roof_guard=makeGuard(roof);
  EXPECT_FALSE(post_guard.clear({0,0,1}));
  EXPECT_FALSE(roof_guard.clear({0,0,1}));
}

TEST(TerrainClearance, ClimbableStepInsideTheBodyDiskStaysPassable) {
  Cells occupied;
  for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y) {
    if(x<5)occupied.insert({x,y,0});
    else if(x>5)occupied.insert({x,y,2});
    else for(int z=0;z<=2;++z)occupied.insert({x,y,z});
  }
  auto guard=makeGuard(occupied);
  // 0.20 m over 0.50 m is inside step + slope * distance.
  EXPECT_TRUE(guard.clear({0,0,1}));
  EXPECT_TRUE(guard.clear({-10,0,1}));
}

TEST(TerrainClearance, RiseAboveTheClimbAllowanceStillBlocks) {
  auto occupied=floor();
  for(int y=-4;y<=4;++y)for(int z=1;z<=8;++z)occupied.insert({3,y,z});
  auto guard=makeGuard(occupied);
  EXPECT_FALSE(guard.clear({0,0,1}));
}

TEST(TerrainClearance, HistoricalLowerBandDoesNotEraseTheHigherObservedSupportSurface) {
  auto occupied=floor();
  for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y)occupied.insert({x,y,2});
  auto guard=makeGuard(occupied);
  EXPECT_FALSE(guard.clear({0,0,1})); // low ghost layer would put body into real floor
  EXPECT_TRUE(guard.clear({0,0,3}));  // keep this measured layer before lowest pruning
}

TEST(TerrainClearance, GeometryAboveFullRobotHeightIsNotAWall) {
  auto occupied=floor();occupied.insert({4,0,16});
  auto guard=makeGuard(occupied);EXPECT_TRUE(guard.clear({0,0,1}));
}

TEST(TerrainClearance, ReadOnlyDetailExplainsTheSameBlockingDecision) {
  auto occupied=floor();for(int z=1;z<=8;++z)occupied.insert({6,0,z});
  auto guard=makeGuard(occupied);
  fast3d::TerrainClearance<Cell,Hash>::Detail detail;
  const bool plain=guard.clear({0,0,1});
  EXPECT_EQ(guard.clear({0,0,1},&detail),plain);
  EXPECT_FALSE(detail.clear);ASSERT_FALSE(detail.blockers.empty());
  const auto &block=detail.blockers.front();
  EXPECT_GT(block.hit_z,block.lower);EXPECT_LE(block.hit_z,block.upper);
  EXPECT_FALSE(block.z_indices.empty());
  EXPECT_EQ(guard.clear({0,0,1}),plain);
}

TEST(TerrainClearance, ArticulatedC1BellyBandKeepsLowTerrainButRejectsTallSolids) {
  auto low=floor(),box=floor(),post=floor();
  for(int z=1;z<=2;++z)low.insert({6,0,z});
  for(int x=5;x<=10;++x)for(int y=-4;y<=4;++y)for(int z=1;z<=5;++z)box.insert({x,y,z});
  for(int z=1;z<=10;++z)post.insert({6,0,z});
  fast3d::TerrainClearance<Cell,Hash> low_guard(low,.1,.67,1.25,.12,.35,.30);
  fast3d::TerrainClearance<Cell,Hash> box_guard(box,.1,.67,1.25,.12,.35,.30);
  fast3d::TerrainClearance<Cell,Hash> post_guard(post,.1,.67,1.25,.12,.35,.30);
  EXPECT_TRUE(low_guard.clear({0,0,1}));
  EXPECT_FALSE(box_guard.clear({0,0,1}));
  EXPECT_FALSE(post_guard.clear({0,0,1}));
  // This is belly clearance, not permission to add a route over a tall step.
}
} // namespace
int main(int argc,char **argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
