#include <gtest/gtest.h>
#include <geonav3d_planner/safety_core.hpp>
#include <geonav3d_planner/cloud_contract.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>
using namespace geonav3d;
int main(int argc,char** argv) {testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
TEST(Freshness, RejectsMissingFutureAndStale) {
 EXPECT_FALSE(fresh(10,0,.5));EXPECT_FALSE(fresh(10,11,.5));EXPECT_FALSE(fresh(10,9,.5));EXPECT_TRUE(fresh(10,9.8,.5));
}
TEST(Sampling, CoversWholeCloudWithinBudget) {
 for(std::size_t n:{1,6000,80000,500000}) {auto s=sampleStride(n,6000);EXPECT_LE((n+s-1)/s,6000u);}
}
TEST(SweptBody, ForwardAndReverseBrake) {
 EXPECT_TRUE(brakingCollision({{.65,0}},{.35,0,0},.4,.17,.035,.2,.45,1));
 EXPECT_TRUE(brakingCollision({{-.65,0}},{-.35,0,0},.4,.17,.035,.2,.45,1));
 EXPECT_FALSE(brakingCollision({{1.5,0}},{.35,0,0},.4,.17,.035,.2,.45,1));
}
TEST(SweptBody, LateralAndRotationCorners) {
 EXPECT_TRUE(brakingCollision({{0,.35}},{0,.3,0},.4,.17,.035,.2,.45,1));
 EXPECT_TRUE(brakingCollision({{.35,.3}},{0,0,.65},.4,.17,.035,.2,.45,1));
 EXPECT_FALSE(brakingCollision({{0,2}},{0,0,.65},.4,.17,.035,.2,.45,1));
}
TEST(SweptBody, NonfiniteFailsClosed) {
 EXPECT_TRUE(brakingCollision({}, {NAN,0,0},.4,.17,.035,.2,.45,1));
}
TEST(Search, DetoursAndCannotCutCorners) {
 int n;auto path=gridDetour(7,21,27,100,[](int i){return i!=24;},[]{return false;},n);
 ASSERT_FALSE(path.empty());EXPECT_EQ(path.front(),21);EXPECT_EQ(path.back(),27);
 for(auto i:path)EXPECT_NE(i,24);
 EXPECT_TRUE(gridDetour(2,0,3,100,[](int i){return i==0||i==3;},[]{return false;},n).empty());
}
TEST(Search, BudgetAndClosedWall) {
 int n;EXPECT_TRUE(gridDetour(10,0,99,1,[](int){return true;},[]{return false;},n).empty());EXPECT_LE(n,1);
 EXPECT_TRUE(gridDetour(10,0,99,100,[](int){return true;},[]{return true;},n).empty());EXPECT_EQ(n,0);
 EXPECT_TRUE(gridDetour(10,0,99,100,[](int i){return i/10!=5;},[]{return false;},n).empty());
}
TEST(CloudContract, RejectsMalformedLayout) {
 sensor_msgs::PointCloud2 cloud;cloud.header.frame_id="map";sensor_msgs::PointCloud2Modifier mod(cloud);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(3);
 EXPECT_TRUE(validXYZ(cloud));cloud.data.pop_back();EXPECT_FALSE(validXYZ(cloud));
 mod.resize(3);cloud.fields[0].datatype=sensor_msgs::PointField::FLOAT64;EXPECT_FALSE(validXYZ(cloud));
}
