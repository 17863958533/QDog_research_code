#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

#include "sim_adapter_core.hpp"

namespace
{
std::string bareFrame(std::string frame)
{
  while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
  return frame;
}

double yawOf(const geometry_msgs::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void logFloorSkip(qdog::FloorSkip skip)
{
  switch (skip) {
    case qdog::FloorSkip::Insufficient:
      ROS_WARN_THROTTLE(10.0, "flat-floor correction skipped: insufficient floor points");
      break;
    case qdog::FloorSkip::NoDominant:
      ROS_WARN_THROTTLE(10.0, "flat-floor correction skipped: no dominant floor");
      break;
    case qdog::FloorSkip::NoArea:
      ROS_WARN_THROTTLE(10.0, "flat-floor correction skipped: floor lacks area");
      break;
    case qdog::FloorSkip::Implausible:
      ROS_WARN_THROTTLE(10.0, "flat-floor correction skipped: implausible floor plane");
      break;
    default:
      break;
  }
}

sensor_msgs::PointCloud2 cloudFromPoints(const std::vector<qdog::Vec3> & points, const ros::Time & stamp)
{
  sensor_msgs::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = "odom";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");
  for (const qdog::Vec3 & point : points) {
    *ix = static_cast<float>(point.x);
    *iy = static_cast<float>(point.y);
    *iz = static_cast<float>(point.z);
    ++ix;
    ++iy;
    ++iz;
  }
  return cloud;
}
}  // namespace

class SimAdapterNode
{
public:
  SimAdapterNode()
  : pnh_("~"), listener_(buffer_)
  {
    qdog::AdapterParams params;
    pnh_.param("ground_voxel", params.ground_voxel, params.ground_voxel);
    pnh_.param("ground_snap_z", params.ground_snap_z, params.ground_snap_z);
    pnh_.param("ground_flat_max_z", params.ground_flat_max_z, params.ground_flat_max_z);
    pnh_.param("ground_flat_spread", params.ground_flat_spread, params.ground_flat_spread);
    pnh_.param("ground_clip_low", params.ground_clip_low, params.ground_clip_low);
    pnh_.param("flat_ground_mode", params.flat_ground_mode, params.flat_ground_mode);
    pnh_.param("ground_refinement", ground_refinement_, true);
    pnh_.param("max_cloud_age", params.max_cloud_age, params.max_cloud_age);
    pnh_.param("max_cloud_skew", params.max_cloud_skew, params.max_cloud_skew);
    core_ = qdog::SimAdapterCore(params);

    pnh_.param("registered_cloud_topic", registered_topic_, std::string("/cloud_registered"));
    pnh_.param("odom_topic", odom_topic_, std::string("/qdog/odom"));
    use_registered_ = !registered_topic_.empty() && registered_topic_ != "raw";

    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/qdog/cloud", 1);
    goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/goal_global", 1);
    if (use_registered_) {
      registered_sub_ = nh_.subscribe(registered_topic_, 1, &SimAdapterNode::onRegistered, this);
    } else {
      upper_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
        "/mid360s/upper/points", 1, [this](const sensor_msgs::PointCloud2::ConstPtr & msg) {
          raw_["upper"] = msg;
        });
      lower_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
        "/mid360s/lower/points", 1, [this](const sensor_msgs::PointCloud2::ConstPtr & msg) {
          raw_["lower"] = msg;
        });
    }
    odom_sub_ = nh_.subscribe(odom_topic_, 1, &SimAdapterNode::onOdom, this);
    goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &SimAdapterNode::onGoal, this);
    click_sub_ = nh_.subscribe("/clicked_point", 1, &SimAdapterNode::onClick, this);
    timer_ = nh_.createTimer(ros::Duration(0.1), &SimAdapterNode::publishCloud, this);
  }

private:
  void onOdom(const nav_msgs::Odometry::ConstPtr & msg)
  {
    have_odom_ = true;
    odom_ = msg->pose.pose.position;
  }

  void onRegistered(const sensor_msgs::PointCloud2::ConstPtr & msg) { registered_ = msg; }

  void publishCloud(const ros::TimerEvent &)
  {
    std::vector<sensor_msgs::PointCloud2::ConstPtr> clouds;
    if (use_registered_) {
      if (registered_) clouds.push_back(registered_);
    } else {
      for (const auto & item : raw_) clouds.push_back(item.second);
    }
    if (clouds.empty()) return;

    const ros::Time now = ros::Time::now();
    if (now < last_published_) last_published_ = ros::Time(0);
    std::vector<qdog::CloudStamp> stamps;
    stamps.reserve(clouds.size());
    for (const auto & cloud : clouds) {
      qdog::CloudStamp stamp;
      stamp.stamp = cloud->header.stamp.toSec();
      stamp.valid = true;
      stamps.push_back(stamp);
    }
    double newest = 0.0;
    const std::vector<std::size_t> selected = qdog::SimAdapterCore::cloudsToMerge(
      now.toSec(), last_published_.toSec(), core_.params().max_cloud_age, core_.params().max_cloud_skew,
      stamps, newest);
    if (selected.empty()) return;

    std::vector<qdog::Vec3> points;
    bool have_body = false;
    double bx = 0, by = 0, bz = 0, byaw = 0;
    for (std::size_t index : selected) {
      const sensor_msgs::PointCloud2 & msg = *clouds[index];
      geometry_msgs::TransformStamped transform;
      geometry_msgs::TransformStamped body;
      sensor_msgs::PointCloud2 cloud;
      try {
        transform = buffer_.lookupTransform("odom", msg.header.frame_id, msg.header.stamp, ros::Duration(0.05));
        body = buffer_.lookupTransform("odom", "base_link", msg.header.stamp, ros::Duration(0.05));
        tf2::doTransform(msg, cloud, transform);
      } catch (const tf2::TransformException & exc) {
        ROS_WARN_THROTTLE(2.0, "cloud transform failed: %s", exc.what());
        continue;
      }
      bx = body.transform.translation.x;
      by = body.transform.translation.y;
      bz = body.transform.translation.z;
      byaw = yawOf(body.transform.rotation);
      have_body = true;
      sensor_msgs::PointCloud2ConstIterator<float> ix(cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iy(cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iz(cloud, "z");
      for (; ix != ix.end(); ++ix, ++iy, ++iz) {
        if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
        if (qdog::SimAdapterCore::keepPoint(*ix, *iy, *iz, bx, by, bz, byaw))
          points.push_back(qdog::Vec3{*ix, *iy, *iz});
      }
    }
    if (have_body && !points.empty()) {
      const qdog::FloorResult floor = core_.normalizeFlatFloor(points, bx, by, bz);
      logFloorSkip(floor.skip);
      points = floor.points;
    }
    if (ground_refinement_) points = core_.refineGround(points);
    points = core_.dedupeVoxels(points);
    if (points.empty()) return;
    cloud_pub_.publish(cloudFromPoints(points, ros::Time(newest)));
    last_published_ = ros::Time(newest);
  }

  void onGoal(const geometry_msgs::PoseStamped::ConstPtr & msg)
  {
    if (!have_odom_) {
      ROS_WARN_THROTTLE(2.0, "goal waiting for %s", odom_topic_.c_str());
      return;
    }
    if (msg->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(2.0, "goal has no frame_id");
      return;
    }
    // Keep the clicked surface height. A return within 5 cm of z=0 is still
    // that surface, not a request to drop the goal onto the ground plane.
    const bool is_2d = false;
    geometry_msgs::PoseStamped pose = *msg;
    const std::string source = bareFrame(pose.header.frame_id);
    if (source != "odom") {
      try {
        const auto transform = buffer_.lookupTransform(
          "odom", source, pose.header.stamp, ros::Duration(0.05));
        tf2::doTransform(pose, pose, transform);
      } catch (const tf2::TransformException & exc) {
        ROS_WARN_THROTTLE(2.0, "goal transform failed: %s", exc.what());
        return;
      }
    }
    qdog::GoalPose in;
    in.x = pose.pose.position.x;
    in.y = pose.pose.position.y;
    in.z = pose.pose.position.z;
    in.orientation = {pose.pose.orientation.w, pose.pose.orientation.x,
                      pose.pose.orientation.y, pose.pose.orientation.z};
    const qdog::GoalPose goal = qdog::finishGlobalGoal(in, is_2d, ros::Time::now().toSec());
    geometry_msgs::PoseStamped out;
    out.header.stamp = ros::Time::now();
    out.header.frame_id = "odom";
    out.pose.position.x = goal.x;
    out.pose.position.y = goal.y;
    out.pose.position.z = goal.z;
    out.pose.orientation.w = goal.orientation.w;
    out.pose.orientation.x = goal.orientation.x;
    out.pose.orientation.y = goal.orientation.y;
    out.pose.orientation.z = goal.orientation.z;
    goal_pub_.publish(out);
    ROS_INFO("global goal xy=(%.2f, %.2f) hint_z=%.2f", goal.x, goal.y, goal.z);
  }

  void onClick(const geometry_msgs::PointStamped::ConstPtr & msg)
  {
    if (msg->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(2.0, "clicked point has no frame_id");
      return;
    }
    geometry_msgs::PointStamped point = *msg;
    const std::string source = bareFrame(point.header.frame_id);
    if (source != "odom") {
      try {
        const auto transform = buffer_.lookupTransform(
          "odom", source, point.header.stamp, ros::Duration(0.05));
        tf2::doTransform(point, point, transform);
      } catch (const tf2::TransformException & exc) {
        ROS_WARN_THROTTLE(2.0, "clicked point transform failed: %s", exc.what());
        return;
      }
    }
    geometry_msgs::PoseStamped out;
    out.header.stamp = ros::Time::now();
    out.header.frame_id = "odom";
    out.pose.position = point.point;
    out.pose.orientation.w = 1.0;
    goal_pub_.publish(out);
    ROS_INFO("clicked surface (%.2f, %.2f, %.2f) -> /goal_global",
             point.point.x, point.point.y, point.point.z);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  qdog::SimAdapterCore core_;
  std::string registered_topic_;
  std::string odom_topic_;
  bool use_registered_{true};
  bool ground_refinement_{true};
  bool have_odom_{false};
  geometry_msgs::Point odom_;
  sensor_msgs::PointCloud2::ConstPtr registered_;
  std::map<std::string, sensor_msgs::PointCloud2::ConstPtr> raw_;
  ros::Time last_published_;
  ros::Publisher cloud_pub_;
  ros::Publisher goal_pub_;
  ros::Subscriber registered_sub_;
  ros::Subscriber upper_sub_;
  ros::Subscriber lower_sub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber goal_sub_;
  ros::Subscriber click_sub_;
  ros::Timer timer_;
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "qdog_sim_adapter");
  SimAdapterNode node;
  ros::spin();
  return 0;
}
