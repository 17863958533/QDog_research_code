// Replay the two raw MID-360 streams slower than recorded, with stamps
// stretched onto the wall clock. FAST-LIO rejects anything older than 0.75 s,
// so a fixed offset plus a slow play rate would still look stale.
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Imu.h>
#include <livox_ros_driver2/CustomMsg.h>

#include <csignal>
#include <cstdlib>
#include <string>
#include <vector>

namespace {
volatile sig_atomic_t g_stop = 0;

void onSignal(int) { g_stop = 1; }

ros::Time sensorTime(const rosbag::MessageInstance& message) {
  if (message.getDataType() == "livox_ros_driver2/CustomMsg") {
    const auto cloud = message.instantiate<livox_ros_driver2::CustomMsg>();
    if (cloud) {
      const uint64_t nanoseconds = cloud->timebase;
      return ros::Time(static_cast<uint32_t>(nanoseconds / 1000000000ULL),
                       static_cast<uint32_t>(nanoseconds % 1000000000ULL));
    }
  } else if (message.getDataType() == "sensor_msgs/Imu") {
    const auto imu = message.instantiate<sensor_msgs::Imu>();
    if (imu && !imu->header.stamp.isZero()) return imu->header.stamp;
  }
  return message.getTime();
}

void shiftCloud(livox_ros_driver2::CustomMsg& cloud, const ros::Duration& shift) {
  cloud.header.stamp += shift;
  const int64_t moved = shift.toNSec();
  cloud.timebase = static_cast<uint64_t>(static_cast<int64_t>(cloud.timebase) + moved);
}
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "qdog_bag_replay", ros::init_options::AnonymousName);
  if (argc < 2) {
    ROS_ERROR("usage: bag_replay <bag> [rate]");
    return 2;
  }
  const std::string path = argv[1];
  double rate = argc >= 3 ? std::atof(argv[2]) : 0.75;
  if (!(rate >= 0.2 && rate <= 1.0)) rate = 0.75;

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  rosbag::Bag bag;
  try {
    bag.open(path, rosbag::bagmode::Read);
  } catch (const rosbag::BagException& error) {
    ROS_ERROR("cannot open bag: %s", error.what());
    return 2;
  }
  const std::vector<std::string> topics = {
      "/livox/lidar_upper", "/livox/lidar_lower",
      "/livox/imu_upper", "/livox/imu_lower"};
  rosbag::View view(bag, rosbag::TopicQuery(topics));
  if (view.size() == 0) {
    ROS_ERROR("bag has no dual-lidar samples");
    return 2;
  }

  ros::NodeHandle node;
  ros::Publisher upper_cloud =
      node.advertise<livox_ros_driver2::CustomMsg>("/livox/lidar_upper", 8);
  ros::Publisher lower_cloud =
      node.advertise<livox_ros_driver2::CustomMsg>("/livox/lidar_lower", 8);
  ros::Publisher upper_imu = node.advertise<sensor_msgs::Imu>("/livox/imu_upper", 200);
  ros::Publisher lower_imu = node.advertise<sensor_msgs::Imu>("/livox/imu_lower", 200);
  ros::Duration(0.6).sleep();

  bool started = false;
  ros::Time bag_origin;
  ros::Time wall_origin;
  std::size_t published = 0;
  for (const rosbag::MessageInstance& message : view) {
    if (!ros::ok() || g_stop) break;
    const ros::Time source = sensorTime(message);
    if (!started) {
      bag_origin = source;
      wall_origin = ros::Time::now();
      started = true;
    }
    // 0.75x playback stretches sensor time so it stays level with the wall clock.
    const double stretched = (source - bag_origin).toSec() / rate;
    const ros::Time target = wall_origin + ros::Duration(stretched) - ros::Duration(0.05);
    const ros::Duration wait = target + ros::Duration(0.05) - ros::Time::now();
    if (wait.toSec() > 0) wait.sleep();
    if (!ros::ok() || g_stop) break;

    const ros::Duration shift = target - source;
    const std::string& topic = message.getTopic();
    if (message.getDataType() == "livox_ros_driver2/CustomMsg") {
      auto cloud = message.instantiate<livox_ros_driver2::CustomMsg>();
      if (!cloud) continue;
      shiftCloud(*cloud, shift);
      if (topic == "/livox/lidar_upper") upper_cloud.publish(cloud);
      else lower_cloud.publish(cloud);
    } else if (message.getDataType() == "sensor_msgs/Imu") {
      auto imu = message.instantiate<sensor_msgs::Imu>();
      if (!imu) continue;
      imu->header.stamp += shift;
      if (topic == "/livox/imu_upper") upper_imu.publish(imu);
      else lower_imu.publish(imu);
    }
    ++published;
  }
  bag.close();
  ROS_INFO("replayed %zu samples at %.2fx", published, rate);
  return g_stop ? 0 : 0;
}
