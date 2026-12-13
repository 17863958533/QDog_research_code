#include <ros/ros.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
int main(int argc,char** argv) {
  ros::init(argc,argv,"validation_map_fixture");ros::NodeHandle nh;
  auto pub=nh.advertise<octomap_msgs::Octomap>("/validation/octomap",1,true);
  octomap::OcTree tree(.1);
  for(int x=-15;x<55;++x)for(int y=-20;y<20;++y)for(int z=0;z<10;++z)
    tree.updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,(z+.5)*.1),z==0,true);
  tree.updateInnerOccupancy();octomap_msgs::Octomap msg;
  octomap_msgs::binaryMapToMsg(tree,msg);msg.header.frame_id="map";msg.header.stamp=ros::Time::now();pub.publish(msg);
  ros::spin();return 0;
}
