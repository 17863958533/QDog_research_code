#include <qdog_lidar_bridge/relocalization_capture.hpp>

#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2_ros/transform_listener.h>

namespace {
namespace capture = qdog_lidar_bridge::relocation_capture;
using Clock = std::chrono::steady_clock;

Eigen::Matrix4f matrix(const geometry_msgs::Transform &transform) {
  const Eigen::Quaternionf rotation(transform.rotation.w, transform.rotation.x,
                                    transform.rotation.y, transform.rotation.z);
  Eigen::Matrix4f result = Eigen::Matrix4f::Identity();
  result.block<3, 3>(0, 0) = rotation.normalized().toRotationMatrix();
  result.block<3, 1>(0, 3) = Eigen::Vector3f(transform.translation.x, transform.translation.y, transform.translation.z);
  return result;
}

Eigen::Matrix4f matrix(const geometry_msgs::Pose &pose) {
  geometry_msgs::Transform transform;
  transform.translation.x = pose.position.x;
  transform.translation.y = pose.position.y;
  transform.translation.z = pose.position.z;
  transform.rotation = pose.orientation;
  return matrix(transform);
}

std::string jsonString(const std::string &text) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : text) {
    if (c == '"' || c == '\\') out << '\\' << c;
    else if (c == '\n') out << "\\n";
    else if (c == '\r') out << "\\r";
    else if (c == '\t') out << "\\t";
    else if (c >= 0x20) out << c;
  }
  out << '"';
  return out.str();
}

void matrixJson(std::ostream &out, const Eigen::Matrix4f &pose) {
  out << '[';
  for (int row = 0; row < 4; ++row) for (int col = 0; col < 4; ++col) {
    if (row || col) out << ',';
    out << pose(row, col);
  }
  out << ']';
}

class Collector {
 public:
  Collector() : private_("~"), listener_(tf_) {
    cloud_sub_ = node_.subscribe("/cloud_registered", 1, &Collector::cloud, this);
    odom_sub_ = node_.subscribe("/qdog/odom", 200, &Collector::odom, this);
    status_pub_ = node_.advertise<std_msgs::String>("/qdog/relocalization_capture/status", 1, true);
    start_service_ = node_.advertiseService("/qdog/relocalization_capture/start", &Collector::start, this);
    finish_service_ = node_.advertiseService("/qdog/relocalization_capture/finish", &Collector::finish, this);
    cancel_service_ = node_.advertiseService("/qdog/relocalization_capture/cancel", &Collector::cancel, this);
    timer_ = node_.createWallTimer(ros::WallDuration(.05), &Collector::tick, this);
    publish();
  }

 private:
  double elapsed() const {
    return state_ == "idle" ? 0. : std::chrono::duration<double>(Clock::now() - started_).count();
  }

  bool start(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    private_.param("mode", mode_, std::string("initial_pose"));
    private_.param("scene", scene_, std::string("indoor"));
    private_.param("generation", generation_, 0);
    private_.param("output_path", path_, std::string());
    if ((mode_ != "initial_pose" && mode_ != "manual_scan" && mode_ != "auto_scan") ||
        (scene_ != "indoor" && scene_ != "outdoor") || path_.empty()) {
      response.success = false;
      response.message = "mode, scene and output_path must identify this capture";
      return true;
    }
    capture_.start(mode_, scene_ == "indoor" ? .15f : .25f);
    pending_.reset();
    started_ = Clock::now();
    last_sample_ = started_ - std::chrono::seconds(1);
    start_stamp_ = ros::Time::now();
    state_ = "collecting";
    reason_ = "collecting timestamped viewpoints";
    response.success = true;
    response.message = "capture started";
    publish();
    return true;
  }

  bool finish(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    if (state_ == "frozen" || state_ == "settling") {
      response.success = true;
      response.message = state_;
    } else if (state_ == "collecting" && capture_.requestFinish(elapsed())) {
      state_ = "settling";
      reason_ = "collecting final stationary frames";
      response.success = true;
      response.message = "capture finishing";
    } else {
      response.success = false;
      response.message = "capture needs 3 seconds, 3 frames and 270 degrees across 18 retained headings";
    }
    publish();
    return true;
  }

  bool cancel(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    state_ = "idle";
    reason_ = "capture cancelled";
    capture_.start(mode_, scene_ == "indoor" ? .15f : .25f);
    pending_.reset();
    response.success = true;
    response.message = "cancelled";
    publish();
    return true;
  }

  void odom(const nav_msgs::Odometry::ConstPtr &message) {
    if (message->header.frame_id != "odom" || message->child_frame_id != "base_link") return;
    const double stamp = message->header.stamp.toSec();
    const Eigen::Matrix4f pose = matrix(message->pose.pose);
    if (!pose.allFinite()) return;
    if (!history_.empty() && stamp < history_.back().stamp) history_.clear();
    if (!history_.empty() && stamp == history_.back().stamp) history_.back() = {stamp, pose};
    else history_.push_back({stamp, pose});
    while (history_.size() > 400) history_.pop_front();
  }

  void cloud(const sensor_msgs::PointCloud2::ConstPtr &message) {
    if (state_ != "collecting" && state_ != "settling") return;
    if (message->header.stamp < start_stamp_ ||
        (message->header.frame_id != "odom" && message->header.frame_id != "camera_init")) return;
    pending_ = message;
  }

  void processCloud() {
    if (!pending_ || Clock::now() - last_sample_ < std::chrono::milliseconds(200)) return;
    const auto message = pending_;
    Eigen::Matrix4f base_pose;
    Eigen::Matrix4f cloud_pose = Eigen::Matrix4f::Identity();
    try {
      if (!capture::poseAt(history_, message->header.stamp.toSec(), base_pose))
        base_pose = matrix(tf_.lookupTransform("odom", "base_link", message->header.stamp).transform);
      if (message->header.frame_id != "odom")
        cloud_pose = matrix(tf_.lookupTransform("odom", message->header.frame_id, message->header.stamp).transform);
    } catch (const tf2::TransformException &error) {
      reason_ = "waiting for pose at cloud timestamp";
      return;
    }
    pending_.reset();
    capture::Cloud source, transformed;
    pcl::fromROSMsg(*message, source);
    pcl::transformPointCloud(source, transformed, cloud_pose);
    if (capture_.add(transformed, base_pose, message->header.stamp.toSec())) {
      last_sample_ = Clock::now();
      reason_ = state_ == "settling" ? "collecting final stationary frames" : "collecting timestamped viewpoints";
    }
  }

  void freeze() {
    const auto &cloud = capture_.freeze();
    bool saved = false;
    std::string write_error;
    try {
      saved = pcl::io::savePCDFileBinary(path_, cloud) == 0;
    } catch (const std::exception &error) {
      write_error = error.what();
    }
    if (!saved) {
      state_ = "failed";
      reason_ = "cannot write capture PCD: " + path_ + (write_error.empty() ? "" : ": " + write_error);
    } else {
      state_ = "frozen";
      reason_ = "capture frozen for registration";
      frozen_elapsed_ = elapsed();
      frozen_points_ = cloud.size();
      std::ofstream metadata(path_ + ".json");
      metadata << statusJson();
    }
    pending_.reset();
    publish();
  }

  std::string statusJson() const {
    const bool collecting = state_ == "collecting";
    const bool ready = collecting && capture_.ready(elapsed());
    const double time = state_ == "frozen" ? frozen_elapsed_ : elapsed();
    const auto delta = capture_.pose().block<2, 1>(0, 3) - capture_.referencePose().block<2, 1>(0, 3);
    std::ostringstream out;
    out << std::setprecision(12) << "{\"generation\":" << generation_ << ",\"state\":" << jsonString(state_)
        << ",\"mode\":" << jsonString(mode_) << ",\"scene\":" << jsonString(scene_)
        << ",\"reason\":" << jsonString(reason_) << ",\"frames\":" << capture_.frames()
        << ",\"elapsed_s\":" << time << ",\"yaw_coverage_deg\":" << capture_.coverageDegrees()
        << ",\"yaw_target_deg\":270,\"retained_heading_bins\":" << capture_.occupiedBins()
        << ",\"heading_bins_total\":24,\"points\":" << (state_ == "frozen" ? frozen_points_ : capture_.pointCount())
        << ",\"finish_ready\":" << (ready ? "true" : "false")
        << ",\"ready_to_stop\":" << (ready && mode_ == "auto_scan" ? "true" : "false")
        << ",\"translation_m\":" << delta.norm() << ",\"cloud_stamp\":" << capture_.stamp()
        << ",\"path\":" << jsonString(state_ == "frozen" ? path_ : "") << ",\"pose\":";
    matrixJson(out, capture_.pose());
    out << ",\"reference_pose\":";
    matrixJson(out, capture_.referencePose());
    out << ",\"heading_bin_points\":[";
    for (std::size_t i = 0; i < capture::kHeadingBins; ++i) {
      if (i) out << ',';
      out << capture_.bucket(i).size();
    }
    out << "]}";
    return out.str();
  }

  void publish() {
    std_msgs::String message;
    message.data = statusJson();
    status_pub_.publish(message);
    last_publish_ = Clock::now();
  }

  void tick(const ros::WallTimerEvent &) {
    if (state_ == "collecting" || state_ == "settling") {
      processCloud();
      const auto translation = capture_.pose().block<2, 1>(0, 3) - capture_.referencePose().block<2, 1>(0, 3);
      if (mode_ != "initial_pose" && translation.norm() > 1.f) {
        state_ = "failed";
        reason_ = "请原地转圈，平面位移已超过1米";
        pending_.reset();
        publish();
      } else if (elapsed() > 120.) {
        state_ = "failed";
        reason_ = "重定位采集超过两分钟仍未完成";
        pending_.reset();
        publish();
      } else if (capture_.shouldFreeze(elapsed())) freeze();
    }
    if (Clock::now() - last_publish_ >= std::chrono::milliseconds(200)) publish();
  }

  ros::NodeHandle node_, private_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  ros::Subscriber cloud_sub_, odom_sub_;
  ros::Publisher status_pub_;
  ros::ServiceServer start_service_, finish_service_, cancel_service_;
  ros::WallTimer timer_;
  sensor_msgs::PointCloud2::ConstPtr pending_;
  std::deque<capture::TimedPose> history_;
  capture::CaptureWindow capture_;
  std::string mode_ = "initial_pose", scene_ = "indoor", state_ = "idle", reason_ = "idle", path_;
  int generation_ = 0;
  std::size_t frozen_points_ = 0;
  double frozen_elapsed_ = 0.;
  ros::Time start_stamp_;
  Clock::time_point started_ = Clock::now(), last_sample_ = Clock::now(), last_publish_ = Clock::now();
};
}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "qdog_relocalization_capture");
  Collector collector;
  ros::spin();
  return 0;
}
