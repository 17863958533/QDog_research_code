#include <fast3d_planner/connected_endpoint.hpp>
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace {
struct Cell {
  int x,y,z;
  bool operator==(const Cell &other) const {return x==other.x && y==other.y && z==other.z;}
};
struct Hash {
  size_t operator()(const Cell &c) const {return (c.x*73856093u)^(c.y*19349663u)^(c.z*83492791u);}
};
using Cells=std::unordered_set<Cell,Hash>;
std::vector<Cell> directions() {
  std::vector<Cell> out;
  for(int x=-1;x<=1;++x) for(int y=-1;y<=1;++y) for(int z=-1;z<=1;++z)
    if(x || y || z) out.push_back({x,y,z});
  return out;
}
auto score(double x,double y,double z) {
  return [=](Cell c) {
    const double dx=.1*(c.x-x),dy=.1*(c.y-y),dz=.1*(c.z-z);
    if(std::hypot(dx,dy)>.25 || std::abs(dz)>.25) return std::numeric_limits<double>::infinity();
    return dx*dx+dy*dy+dz*dz;
  };
}
auto allow=[](Cell,Cell){return true;};
auto keep_running=[](){return false;};

TEST(ConnectedEndpoint, NearbyMeasuredGroundReplacesDisconnectedNoiseIsland) {
  Cells cells;
  for(int x=0;x<=10;++x) cells.insert({x,0,3});
  cells.insert({10,1,1}); // lower noisy patch, separated by two vertical cells
  const Cells original=cells;
  auto result=fast3d::connectedEndpoint(Cell{0,0,3},Cell{10,1,1},cells,directions(),allow,
                                       score(10.2,.3,1.5),keep_running,200000);
  EXPECT_EQ(result.kind,fast3d::EndpointKind::Fallback);
  EXPECT_EQ(result.endpoint,(Cell{10,0,3}));
  EXPECT_EQ(cells,original); // no generated free voxels or changed graph
}

TEST(ConnectedEndpoint, SolidBarrierCannotBeJumpedToReachTheOtherSide) {
  Cells cells;
  for(int x=0;x<=4;++x) cells.insert({x,0,1});
  for(int x=6;x<=9;++x) cells.insert({x,0,1}); // x=5 is occupied, never a candidate
  auto result=fast3d::connectedEndpoint(Cell{0,0,1},Cell{9,0,1},cells,directions(),allow,
                                       score(9,0,1),keep_running,200000);
  EXPECT_EQ(result.kind,fast3d::EndpointKind::Disconnected);
}

TEST(ConnectedEndpoint, AnUnobservedGapRemainsDisconnected) {
  Cells cells{{0,0,1},{1,0,1},{8,0,1},{9,0,1}};
  auto result=fast3d::connectedEndpoint(Cell{0,0,1},Cell{9,0,1},cells,directions(),allow,
                                       score(9,0,1),keep_running,200000);
  EXPECT_EQ(result.kind,fast3d::EndpointKind::Disconnected);
  EXPECT_EQ(result.discovered,2u);
}

TEST(ConnectedEndpoint, ConnectedGoalIsPreservedEvenWhenAnotherCandidateIsCloser) {
  Cells cells;
  for(int x=0;x<=10;++x) cells.insert({x,0,1});
  auto result=fast3d::connectedEndpoint(Cell{0,0,1},Cell{10,0,1},cells,directions(),allow,
                                       score(6.2,0,1),keep_running,200000);
  EXPECT_EQ(result.kind,fast3d::EndpointKind::Connected);
  EXPECT_EQ(result.endpoint,(Cell{10,0,1}));
}

TEST(ConnectedEndpoint, ExistingEdgeRestrictionsAreNotRelaxed) {
  Cells cells;
  for(int x=0;x<=9;++x) cells.insert({x,0,1});
  auto blocked=[](Cell a,Cell b) {return !((a.x==4 && b.x==5)||(a.x==5 && b.x==4));};
  auto result=fast3d::connectedEndpoint(Cell{0,0,1},Cell{9,0,1},cells,directions(),blocked,
                                       score(9,0,1),keep_running,200000);
  EXPECT_EQ(result.kind,fast3d::EndpointKind::Disconnected);
  EXPECT_EQ(result.discovered,5u);
}

TEST(ConnectedEndpoint, BothTimeAndDiscoveredCellBudgetsStopWithoutReturningFallback) {
  Cells cells;
  for(int x=0;x<=10;++x) cells.insert({x,0,1});
  auto time_stop=fast3d::connectedEndpoint(Cell{0,0,1},Cell{10,0,1},cells,directions(),allow,
                                          score(0,0,1),[](){return true;},200000);
  EXPECT_EQ(time_stop.kind,fast3d::EndpointKind::Budget);
  auto cell_stop=fast3d::connectedEndpoint(Cell{0,0,1},Cell{10,0,1},cells,directions(),allow,
                                          score(0,0,1),keep_running,3);
  EXPECT_EQ(cell_stop.kind,fast3d::EndpointKind::Budget);
}

TEST(ConnectedEndpoint, ConnectedButOutOfBoundsInitialSnapCannotBypassGoalLimits) {
  Cells cells;
  for(int x=0;x<=10;++x)cells.insert({x,0,1});
  auto replacement=fast3d::connectedEndpoint(Cell{0,0,1},Cell{10,0,1},cells,directions(),allow,
                                            score(6.2,0,1),keep_running,200000,false);
  EXPECT_EQ(replacement.kind,fast3d::EndpointKind::Fallback);
  EXPECT_EQ(replacement.endpoint,(Cell{6,0,1}));
  auto none=fast3d::connectedEndpoint(Cell{0,0,1},Cell{10,0,1},cells,directions(),allow,
                                     score(15,0,1),keep_running,200000,false);
  EXPECT_EQ(none.kind,fast3d::EndpointKind::Disconnected);
}
} // namespace

int main(int argc,char **argv) {
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
