#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <nav_msgs/Odometry.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

// Qdog publishes a registered cloud, not an octomap. The Fast3D global
// planner only needs the occupied surface, so each return is inserted as a
// hit. Raycasting is left off: carving free space makes the tree huge and
// blocks path planning for the whole rebuild.
class CloudToOctomap
{
public:
  CloudToOctomap(ros::NodeHandle & nh, ros::NodeHandle & pnh)
  : tree_(pnh.param("resolution", 0.10))
  {
    std::string cloud_topic;
    std::string saved_map_topic;
    std::string odom_topic;
    std::string octomap_topic;
    pnh.param<std::string>("cloud_topic", cloud_topic, std::string("/qdog/cloud"));
    pnh.param<std::string>("saved_map_topic", saved_map_topic, std::string());
    require_saved_map_ = !saved_map_topic.empty();
    pnh.param<std::string>("odom_topic", odom_topic, std::string("/qdog/odom"));
    pnh.param<std::string>("octomap_topic", octomap_topic, std::string("/octomap"));
    pnh.param("frame_id", frame_id_, std::string("odom"));
    pnh.param("max_range", max_range_, 30.0);
    pnh.param("min_z", min_z_, -0.3);
    pnh.param("max_z", max_z_, 2.0);
    double rate = 1.0;
    pnh.param("publish_rate", rate, 1.0);

    cloud_sub_ = nh.subscribe(cloud_topic, 1, &CloudToOctomap::onCloud, this);
    if (!saved_map_topic.empty())
      saved_map_sub_ = nh.subscribe(saved_map_topic, 1, &CloudToOctomap::onSavedMap, this);
    odom_sub_ = nh.subscribe(odom_topic, 20, &CloudToOctomap::onOdom, this);
    map_pub_ = nh.advertise<octomap_msgs::Octomap>(octomap_topic, 1, true);
    timer_ = nh.createTimer(ros::Duration(1.0 / std::max(0.2, rate)), &CloudToOctomap::publish, this);
    ROS_INFO("fast3d_cloud_to_octomap: %s + %s -> %s at %.2f m",
             cloud_topic.c_str(), odom_topic.c_str(), octomap_topic.c_str(), tree_.getResolution());
  }

private:
  void onOdom(const nav_msgs::OdometryConstPtr & msg)
  {
    origin_ = octomap::point3d(
      static_cast<float>(msg->pose.pose.position.x),
      static_cast<float>(msg->pose.pose.position.y),
      static_cast<float>(msg->pose.pose.position.z));
    have_origin_ = true;
  }

  void onCloud(const sensor_msgs::PointCloud2ConstPtr & msg)
  {
    // A relocalized global cloud replaces this tree. Live points stay out of
    // it so the global route is the blue map, while ROG-Map keeps the live cloud.
    if (saved_map_loaded_ || !have_origin_ || msg->data.empty()) return;
    if (require_saved_map_ && msg->header.frame_id != frame_id_)
    {
      ROS_WARN_THROTTLE(5.0, "Ignoring live cloud outside saved-map frame %s", frame_id_.c_str());
      return;
    }
    const double max_range_sq = max_range_ * max_range_;
    bool has_points = false;
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz)
    {
      if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
      if (*iz < min_z_ || *iz > max_z_) continue;
      has_points = true;
      const double dx = static_cast<double>(*ix) - origin_.x();
      const double dy = static_cast<double>(*iy) - origin_.y();
      const double dz = static_cast<double>(*iz) - origin_.z();
      if (dx * dx + dy * dy + dz * dz > max_range_sq) continue;
      octomap::OcTreeKey key;
      if (!tree_.coordToKeyChecked(octomap::point3d(*ix, *iy, *iz), key)) continue;
      const octomap::OcTreeNode * node = tree_.search(key);
      if (node && tree_.isNodeOccupied(node)) continue;
      tree_.updateNode(key, true, true);
      dirty_ = true;
    }
    if (has_points && !require_saved_map_ && !msg->header.frame_id.empty())
    {
      frame_id_ = msg->header.frame_id;
    }
  }

  static uint32_t savedGeneration(const sensor_msgs::PointCloud2 & msg)
  {
    // The relocalization publisher writes the frozen generation into stamp.sec
    // and sets stamp.nsec to 1. A normal timestamp is not a new generation.
    if (msg.header.stamp.nsec == 1)
      return static_cast<uint32_t>(msg.header.stamp.sec);
    return 0;
  }

  void onSavedMap(const sensor_msgs::PointCloud2ConstPtr & msg)
  {
    // Points are already in odom: the same warp that draws the blue cloud.
    // Insert them as occupied hits. Do not raycast, and do not keep the live cloud.
    if (msg->header.frame_id != frame_id_)
    {
      ROS_ERROR("Saved map frame %s does not match octomap frame %s",
                msg->header.frame_id.c_str(), frame_id_.c_str());
      return;
    }
    const uint32_t generation = savedGeneration(*msg);
    if (have_generation_ && generation == loaded_generation_) return;
    tree_.clear();
    have_generation_ = true;
    loaded_generation_ = generation;
    saved_map_loaded_ = false;
    if (msg->width * msg->height == 0 || msg->data.empty())
    {
      dirty_ = true;
      ROS_INFO("Cleared global octomap for localization generation %u", generation);
      publishDirtyMap();
      return;
    }
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
    size_t accepted = 0;
    size_t inserted = 0;
    for (; ix != ix.end(); ++ix, ++iy, ++iz)
    {
      if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
      if (*iz < min_z_ || *iz > max_z_) continue;
      octomap::OcTreeKey key;
      const octomap::point3d point(*ix, *iy, *iz);
      if (!tree_.coordToKeyChecked(point, key)) continue;
      ++accepted;
      const octomap::OcTreeNode * node = tree_.search(key);
      if (node && tree_.isNodeOccupied(node)) continue;
      tree_.updateNode(key, true, true);
      ++inserted;
    }
    dirty_ = true;
    if (accepted == 0)
    {
      ROS_INFO("Cleared global octomap for localization generation %u", generation);
    }
    else
    {
      saved_map_loaded_ = true;
      ROS_INFO("Loaded relocalized global map generation %u: %zu valid points, %zu occupied cells",
               generation, accepted, inserted);
    }
    publishDirtyMap();
  }

  void publish(const ros::TimerEvent &)
  {
    publishDirtyMap();
  }

  void publishDirtyMap()
  {
    if (!dirty_) return;
    tree_.updateInnerOccupancy();
    tree_.prune();
    octomap_msgs::Octomap map;
    map.header.stamp = ros::Time::now();
    map.header.frame_id = frame_id_;
    if (!octomap_msgs::fullMapToMsg(tree_, map)) return;
    dirty_ = false;
    map_pub_.publish(map);
  }

  octomap::OcTree tree_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber saved_map_sub_;
  ros::Subscriber odom_sub_;
  ros::Publisher map_pub_;
  ros::Timer timer_;
  octomap::point3d origin_;
  std::string frame_id_;
  double max_range_{30.0};
  double min_z_{-0.3};
  double max_z_{2.0};
  bool have_origin_{false};
  bool dirty_{false};
  bool saved_map_loaded_{false};
  bool require_saved_map_{false};
  bool have_generation_{false};
  uint32_t loaded_generation_{0};
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "fast3d_cloud_to_octomap");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  CloudToOctomap node(nh, pnh);
  ros::spin();
  return 0;
}
