// FAST-LIO camera_init/body pose -> local odom/base_link. No Python on this path.
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using Mat4 = Eigen::Matrix4d;
using Vec3 = Eigen::Vector3d;

struct Recovery {
  ros::Time stamp;
  Mat4 pose;
  int count;
};

Mat4 matrixFromPose(const geometry_msgs::Point& position, const geometry_msgs::Quaternion& orientation) {
  Eigen::Quaterniond q(orientation.w, orientation.x, orientation.y, orientation.z);
  const double norm = q.norm();
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.1)
    throw std::runtime_error("invalid pose quaternion");
  q.normalize();
  Mat4 matrix = Mat4::Identity();
  matrix.topLeftCorner<3, 3>() = q.toRotationMatrix();
  matrix(0, 3) = position.x;
  matrix(1, 3) = position.y;
  matrix(2, 3) = position.z;
  if (!matrix.allFinite()) throw std::runtime_error("nonfinite pose");
  return matrix;
}

Mat4 matrixFromTranslationRotation(const geometry_msgs::Vector3& translation,
                                   const geometry_msgs::Quaternion& rotation) {
  geometry_msgs::Point point;
  point.x = translation.x;
  point.y = translation.y;
  point.z = translation.z;
  return matrixFromPose(point, rotation);
}

void poseFromMatrix(const Mat4& matrix, geometry_msgs::Pose& pose) {
  pose.position.x = matrix(0, 3);
  pose.position.y = matrix(1, 3);
  pose.position.z = matrix(2, 3);
  Eigen::Quaterniond q(matrix.topLeftCorner<3, 3>());
  q.normalize();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
}

geometry_msgs::TransformStamped transformFromMatrix(const ros::Time& stamp, const std::string& parent,
                                                    const std::string& child, const Mat4& matrix) {
  geometry_msgs::TransformStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  message.transform.translation.x = matrix(0, 3);
  message.transform.translation.y = matrix(1, 3);
  message.transform.translation.z = matrix(2, 3);
  Eigen::Quaterniond q(matrix.topLeftCorner<3, 3>());
  q.normalize();
  message.transform.rotation.x = q.x();
  message.transform.rotation.y = q.y();
  message.transform.rotation.z = q.z();
  message.transform.rotation.w = q.w();
  return message;
}

double rotationAngle(const Mat4& old_pose, const Mat4& new_pose) {
  const Eigen::Matrix3d relative = old_pose.topLeftCorner<3, 3>().transpose() * new_pose.topLeftCorner<3, 3>();
  const double cosine = std::max(-1.0, std::min(1.0, (relative.trace() - 1.0) / 2.0));
  return std::acos(cosine);
}

bool measurementIsFresh(const ros::Time& stamp, const ros::Time& now, double max_age) {
  const double age = (now - stamp).toSec();
  return stamp.toSec() > 0.0 && age >= -0.05 && age <= max_age;
}

Mat4 localOrigin(const Mat4& camera_base, double base_height) {
  const Eigen::Matrix3d rotation = camera_base.topLeftCorner<3, 3>();
  const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  const double c = std::cos(yaw), s = std::sin(yaw);
  Mat4 no_yaw = Mat4::Identity();
  no_yaw.topLeftCorner<3, 3>() << c, s, 0, -s, c, 0, 0, 0, 1;
  Mat4 initial_base = no_yaw * camera_base;
  initial_base.block<3, 1>(0, 3) = Vec3(0, 0, base_height);
  return initial_base * camera_base.inverse();
}

std::pair<Vec3, double> fitPlane(const std::vector<Vec3>& data) {
  Vec3 centre = Vec3::Zero();
  for (const Vec3& point : data) centre += point;
  centre /= static_cast<double>(data.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const Vec3& point : data) {
    const Vec3 delta = point - centre;
    covariance += delta * delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  Vec3 normal = solver.eigenvectors().col(0);
  if (normal.z() < 0) normal = -normal;
  return {normal, -normal.dot(centre)};
}

double quantile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0;
  const double rank = fraction * static_cast<double>(values.size() - 1);
  const size_t lower = static_cast<size_t>(std::floor(rank));
  const size_t upper = static_cast<size_t>(std::ceil(rank));
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(lower), values.end());
  const double low = values[lower];
  if (upper == lower) return low;
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(upper), values.end());
  return low + (values[upper] - low) * (rank - static_cast<double>(lower));
}

std::pair<Vec3, double> certifyGroundPlane(const std::vector<Vec3>& inliers, const Vec3& base_position) {
  std::vector<Vec3> floor;
  floor.reserve(inliers.size());
  std::vector<uint64_t> seen;
  seen.reserve(inliers.size());
  for (const Vec3& point : inliers) {
    const auto ix = static_cast<int64_t>(std::floor(point.x() / 0.05));
    const auto iy = static_cast<int64_t>(std::floor(point.y() / 0.05));
    const uint64_t key = (static_cast<uint64_t>(ix) << 32) ^ static_cast<uint32_t>(iy);
    if (std::find(seen.begin(), seen.end(), key) != seen.end()) continue;
    seen.push_back(key);
    floor.push_back(point);
  }
  if (floor.size() < 80) throw std::runtime_error("too few spatially distinct floor points");
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const Vec3& point : floor) mean += point.head<2>();
  mean /= static_cast<double>(floor.size());
  for (const Vec3& point : floor) {
    const Eigen::Vector2d delta = point.head<2>() - mean;
    covariance += delta * delta.transpose();
  }
  covariance /= std::max(1.0, static_cast<double>(floor.size() - 1));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
  const Eigen::Vector2d eigenvalues = solver.eigenvalues();
  std::vector<double> xs, ys;
  xs.reserve(floor.size());
  ys.reserve(floor.size());
  for (const Vec3& point : floor) {
    xs.push_back(point.x());
    ys.push_back(point.y());
  }
  const Eigen::Vector2d spans(quantile(xs, 0.95) - quantile(xs, 0.05), quantile(ys, 0.95) - quantile(ys, 0.05));
  if (eigenvalues[0] < 0.04 || eigenvalues[0] / std::max(eigenvalues[1], 1e-12) < 0.02 || spans.minCoeff() < 0.6)
    throw std::runtime_error("ground points lack observable two-dimensional support");
  const auto [normal, offset] = fitPlane(floor);
  if (normal.z() < std::cos(10.0 * M_PI / 180.0))
    throw std::runtime_error("fitted floor exceeds horizontal initialization slope limit");
  std::vector<double> residual;
  residual.reserve(floor.size());
  for (const Vec3& point : floor) residual.push_back(std::abs(normal.dot(point) + offset));
  if (quantile(residual, 0.95) > 0.02) throw std::runtime_error("floor TLS residual exceeds 20mm");
  double nearest = std::numeric_limits<double>::infinity();
  for (const Vec3& point : floor) nearest = std::min(nearest, (point.head<2>() - base_position.head<2>()).norm());
  const double height = normal.dot(base_position) + offset;
  if (nearest > 1.5 || height < 0.03 || height > 1.5)
    throw std::runtime_error("floor support too far from body or implied height implausible");
  std::vector<size_t> order(floor.size());
  std::iota(order.begin(), order.end(), 0);
  std::mt19937 rng(91);
  std::shuffle(order.begin(), order.end(), rng);
  std::vector<std::pair<Vec3, double>> fold_planes;
  const size_t folds = 3;
  for (size_t fold = 0; fold < folds; ++fold) {
    const size_t begin = fold * floor.size() / folds;
    const size_t end = (fold + 1) * floor.size() / folds;
    std::vector<Vec3> subset;
    subset.reserve(end - begin);
    for (size_t index = begin; index < end; ++index) subset.push_back(floor[order[index]]);
    if (subset.size() < 3) throw std::runtime_error("independent floor subsets disagree");
    const auto [part_normal, part_offset] = fitPlane(subset);
    const double angle = std::acos(std::max(-1.0, std::min(1.0, normal.dot(part_normal))));
    if (angle > M_PI / 180.0 || std::abs(offset - part_offset) > 0.015)
      throw std::runtime_error("independent floor subsets disagree");
    for (const auto& previous : fold_planes) {
      const double pair_angle = std::acos(std::max(-1.0, std::min(1.0, previous.first.dot(part_normal))));
      if (pair_angle > M_PI / 180.0 || std::abs(previous.second - part_offset) > 0.015)
        throw std::runtime_error("independent floor subsets disagree");
    }
    fold_planes.emplace_back(part_normal, part_offset);
  }
  return {normal, offset};
}

std::pair<Vec3, double> fitGround(const std::vector<Vec3>& points, const Vec3& base_position, double min_drop) {
  if (!std::isfinite(min_drop) || min_drop <= 0) throw std::runtime_error("ground minimum drop must be positive");
  std::vector<Vec3> candidates;
  for (const Vec3& point : points) {
    if (!point.allFinite()) continue;
    if ((point.head<2>() - base_position.head<2>()).squaredNorm() >= 100.0) continue;
    if (point.z() >= base_position.z() - min_drop) continue;
    candidates.push_back(point);
  }
  if (candidates.size() < 120) throw std::runtime_error("too few low, nearby points for ground alignment");
  std::mt19937 rng(17);
  if (candidates.size() > 1000) {
    std::shuffle(candidates.begin(), candidates.end(), rng);
    candidates.resize(1000);
  }
  struct Hypothesis { int count; Vec3 normal; double offset; std::vector<char> inliers; };
  std::vector<Hypothesis> hypotheses;
  std::uniform_int_distribution<int> pick(0, static_cast<int>(candidates.size()) - 1);
  for (int attempt = 0; attempt < 300; ++attempt) {
    int ia = pick(rng), ib = pick(rng), ic = pick(rng);
    if (ia == ib || ib == ic || ia == ic) continue;
    const Vec3& a = candidates[ia];
    Vec3 normal = (candidates[ib] - a).cross(candidates[ic] - a);
    const double size = normal.norm();
    if (size < 1e-5) continue;
    normal /= size;
    if (normal.z() < 0) normal = -normal;
    if (normal.z() < 0.85) continue;
    std::vector<char> inliers(candidates.size(), 0);
    int count = 0;
    for (size_t i = 0; i < candidates.size(); ++i) {
      if (std::abs(normal.dot(candidates[i] - a)) < 0.02) {
        inliers[i] = 1;
        ++count;
      }
    }
    if (count < std::max(100, static_cast<int>(0.20 * candidates.size()))) continue;
    const double offset = -normal.dot(a);
    auto same = std::find_if(hypotheses.begin(), hypotheses.end(), [&](const Hypothesis& hypothesis) {
      return normal.dot(hypothesis.normal) > std::cos(2.0 * M_PI / 180.0) && std::abs(offset - hypothesis.offset) < 0.04;
    });
    if (same == hypotheses.end()) hypotheses.push_back({count, normal, offset, inliers});
    else if (count > same->count) *same = {count, normal, offset, inliers};
  }
  std::sort(hypotheses.begin(), hypotheses.end(), [](const Hypothesis& a, const Hypothesis& b) { return a.count > b.count; });
  if (hypotheses.size() > 12) hypotheses.resize(12);
  std::optional<std::runtime_error> rejection;
  std::vector<std::pair<Vec3, double>> certified;
  for (const Hypothesis& hypothesis : hypotheses) {
    int adjacent = 0;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const double residual = std::abs(hypothesis.normal.dot(candidates[i]) + hypothesis.offset);
      if (residual >= 0.02 && residual < 0.08) ++adjacent;
    }
    if (hypothesis.count < 1.2 * adjacent) continue;
    std::vector<Vec3> support;
    for (size_t i = 0; i < candidates.size(); ++i)
      if (hypothesis.inliers[i]) support.push_back(candidates[i]);
    try {
      const auto plane = certifyGroundPlane(support, base_position);
      const bool duplicate = std::any_of(certified.begin(), certified.end(), [&](const auto& item) {
        return plane.first.dot(item.first) > std::cos(2.0 * M_PI / 180.0) && std::abs(plane.second - item.second) < 0.04;
      });
      if (!duplicate) certified.push_back(plane);
    } catch (const std::runtime_error& error) {
      if (!rejection) rejection = error;
    }
  }
  if (certified.empty()) {
    if (rejection) throw *rejection;
    throw std::runtime_error("no certifiable horizontal ground plane");
  }
  if (certified.size() > 1) throw std::runtime_error("ambiguous horizontal ground planes");
  return certified.front();
}

Mat4 groundOrigin(const Mat4& camera_base, const std::vector<Vec3>& points, double min_drop) {
  const auto [normal, offset] = fitGround(points, camera_base.block<3, 1>(0, 3), min_drop);
  const Vec3 up(0, 0, 1);
  const Vec3 cross = normal.cross(up);
  Eigen::Matrix3d skew;
  skew << 0, -cross.z(), cross.y(), cross.z(), 0, -cross.x(), -cross.y(), cross.x(), 0;
  Mat4 level = Mat4::Identity();
  level.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() + skew + (skew * skew) / (1.0 + normal.z());
  level(2, 3) = offset;
  const Mat4 levelled_base = level * camera_base;
  const double yaw = std::atan2(levelled_base(1, 0), levelled_base(0, 0));
  const double c = std::cos(yaw), s = std::sin(yaw);
  Mat4 heading = Mat4::Identity();
  heading.topLeftCorner<3, 3>() << c, s, 0, -s, c, 0, 0, 0, 1;
  Mat4 anchored = heading * level;
  const Mat4 first_base = anchored * camera_base;
  anchored(0, 3) -= first_base(0, 3);
  anchored(1, 3) -= first_base(1, 3);
  return anchored;
}

std::vector<Vec3> cloudPoints(const sensor_msgs::PointCloud2& cloud) {
  std::vector<Vec3> points;
  points.reserve(cloud.width * cloud.height);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
    points.emplace_back(*x, *y, *z);
  }
  return points;
}

class FastlioOdom {
 public:
  FastlioOdom() : nh_(), pnh_("~"), listener_(buffer_) {
    bool gazebo_tf = false;
    ros::param::param("/c1/publish_odom_tf", gazebo_tf, false);
    if (gazebo_tf) {
      throw std::runtime_error("Gazebo /c1/publish_odom_tf is true; start sim with publish_odom_tf:=false before enabling FAST-LIO navigation TF");
    }
    pub_ = nh_.advertise<nav_msgs::Odometry>("/qdog/odom", 10);
    pnh_.param("initial_base_height", initial_base_height_, 0.53);
    pnh_.param("align_ground", align_ground_, true);
    pnh_.param("ground_min_drop", ground_min_drop_, 0.25);
    pnh_.param("imu_frame", imu_frame_, std::string("mid360s_upper_imu"));
    pnh_.param("validate_lidar_extrinsics", validate_lidar_extrinsics_, false);
    pnh_.param("max_speed", max_speed_, 2.0);
    pnh_.param("max_angular_speed", max_angular_speed_, 3.0);
    pnh_.param("max_gap", max_gap_, 2.0);
    pnh_.param("max_age", max_age_, 0.75);
    pnh_.param("max_recovery_displacement", max_recovery_displacement_, 0.75);
    pnh_.param("max_recovery_rotation", max_recovery_rotation_, 1.0);
    if (align_ground_) cloud_sub_ = nh_.subscribe("/cloud_registered", 1, &FastlioOdom::cloud, this);
    odom_sub_ = nh_.subscribe("/Odometry", 10, &FastlioOdom::callback, this);
  }

 private:
  void cloud(const sensor_msgs::PointCloud2ConstPtr& message) {
    if (anchor_ || message->header.frame_id != "camera_init") return;
    ground_cloud_ = message;
  }

  Mat4 fixedMount() {
    if (imu_base_) return *imu_base_;
    const auto transform = buffer_.lookupTransform(imu_frame_, "base_link", ros::Time(0), ros::Duration(0.05)).transform;
    Mat4 mount = matrixFromTranslationRotation(transform.translation, transform.rotation);
    if (validate_lidar_extrinsics_) {
      std::vector<double> rotation, translation;
      if (!ros::param::get("/mapping/extrinsic_R", rotation) || rotation.size() != 9 ||
          !ros::param::get("/mapping/extrinsic_T", translation) || translation.size() != 3)
        throw std::runtime_error("FAST-LIO extrinsics disagree with live base_link to IMU TF");
      Eigen::Matrix3d expected;
      expected << rotation[0], rotation[1], rotation[2], rotation[3], rotation[4], rotation[5], rotation[6], rotation[7], rotation[8];
      const Vec3 shift(translation[0], translation[1], translation[2]);
      const Eigen::Matrix3d mount_rotation = mount.topLeftCorner<3, 3>();
      const Vec3 mount_translation = mount.block<3, 1>(0, 3);
      if (!expected.allFinite() || !shift.allFinite() ||
          (expected - mount_rotation).cwiseAbs().maxCoeff() > 1e-6 ||
          (shift - mount_translation).cwiseAbs().maxCoeff() > 1e-6)
        throw std::runtime_error("FAST-LIO extrinsics disagree with live base_link to IMU TF");
    }
    imu_base_ = mount;
    return mount;
  }

  bool recoverGap(const ros::Time& stamp, const Mat4& odom_base) {
    if (!recovery_) {
      recovery_ = Recovery{stamp, odom_base, 1};
      const double displacement = (odom_base.block<3, 1>(0, 3) - previous_->second.block<3, 1>(0, 3)).norm();
      ROS_WARN("FAST-LIO odom gap of %.2f m; waiting for stable estimates", displacement);
      return false;
    }
    const double dt = (stamp - recovery_->stamp).toSec();
    if (dt <= 0) return false;
    const double speed = (odom_base.block<3, 1>(0, 3) - recovery_->pose.block<3, 1>(0, 3)).norm() / dt;
    const double angular = rotationAngle(recovery_->pose, odom_base) / dt;
    const bool steady = dt <= max_gap_ && speed <= max_speed_ && angular <= max_angular_speed_;
    const int count = steady ? recovery_->count + 1 : 1;
    recovery_ = Recovery{stamp, odom_base, count};
    if (count < 3) return false;
    recovery_.reset();
    ROS_INFO("FAST-LIO odom recovered after stable estimates");
    return true;
  }

  void callback(const nav_msgs::OdometryConstPtr& message) {
    const ros::Time stamp = message->header.stamp;
    if (message->header.frame_id != "camera_init" || message->child_frame_id != "body") {
      ROS_ERROR_THROTTLE(2, "FAST-LIO odom has unexpected frames %s -> %s",
                         message->header.frame_id.c_str(), message->child_frame_id.c_str());
      return;
    }
    if (!measurementIsFresh(stamp, ros::Time::now(), max_age_)) {
      ROS_WARN_THROTTLE(2, "FAST-LIO odom measurement is stale or invalid");
      return;
    }
    Mat4 camera_base;
    try {
      camera_base = matrixFromPose(message->pose.pose.position, message->pose.pose.orientation) * fixedMount();
    } catch (const std::exception& error) {
      ROS_WARN_THROTTLE(2, "FAST-LIO odom waiting for fixed mount: %s", error.what());
      return;
    }
    if (previous_ && stamp <= previous_->first) {
      if (stamp < previous_->first)
        ROS_WARN_THROTTLE(2, "FAST-LIO time moved backward; ignoring this sample");
      return;
    }
    if (!anchor_) {
      if (align_ground_) {
        if (!ground_cloud_ || std::abs((ground_cloud_->header.stamp - stamp).toSec()) > 0.15) {
          ROS_WARN_THROTTLE(2, "FAST-LIO odom waiting for matching registered cloud");
          return;
        }
        try {
          anchor_ = groundOrigin(camera_base, cloudPoints(*ground_cloud_), ground_min_drop_);
        } catch (const std::exception& error) {
          ROS_WARN_THROTTLE(2, "FAST-LIO odom waiting for floor: %s", error.what());
          return;
        }
        ground_cloud_.reset();
      } else {
        anchor_ = localOrigin(camera_base, initial_base_height_);
      }
      static_tf_.sendTransform(transformFromMatrix(stamp, "odom", "camera_init", *anchor_));
    }
    const Mat4 odom_base = (*anchor_) * camera_base;
    Vec3 twist_linear = Vec3::Zero(), twist_angular = Vec3::Zero();
    if (previous_) {
      const double dt = (stamp - previous_->first).toSec();
      if (dt > max_gap_ || recovery_) {
        if (!recoverGap(stamp, odom_base)) return;
      } else {
        const Vec3 world_velocity = (odom_base.block<3, 1>(0, 3) - previous_->second.block<3, 1>(0, 3)) / dt;
        const Eigen::Matrix3d relative = previous_->second.topLeftCorner<3, 3>().transpose() * odom_base.topLeftCorner<3, 3>();
        const double angle = rotationAngle(previous_->second, odom_base);
        if (world_velocity.norm() > max_speed_ || angle / dt > max_angular_speed_) {
          ROS_WARN_THROTTLE(2, "FAST-LIO pose jump; holding navigation odom");
          return;
        }
        twist_linear = odom_base.topLeftCorner<3, 3>().transpose() * world_velocity;
        const Eigen::Matrix3d antisymmetric = (relative - relative.transpose()) / (2.0 * dt);
        const double scale = angle > 1e-5 ? angle / std::sin(angle) : 1.0;
        const Vec3 previous_body_rate = scale * Vec3(antisymmetric(2, 1), antisymmetric(0, 2), antisymmetric(1, 0));
        twist_angular = relative.transpose() * previous_body_rate;
      }
    }
    nav_msgs::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    poseFromMatrix(odom_base, odom.pose.pose);
    odom.twist.twist.linear.x = twist_linear.x();
    odom.twist.twist.linear.y = twist_linear.y();
    odom.twist.twist.linear.z = twist_linear.z();
    odom.twist.twist.angular.x = twist_angular.x();
    odom.twist.twist.angular.y = twist_angular.y();
    odom.twist.twist.angular.z = twist_angular.z();
    pub_.publish(odom);
    dynamic_tf_.sendTransform(transformFromMatrix(stamp, "odom", "base_link", odom_base));
    previous_ = std::make_pair(stamp, odom_base);
  }

  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::StaticTransformBroadcaster static_tf_;
  tf2_ros::TransformBroadcaster dynamic_tf_;
  ros::Publisher pub_;
  ros::Subscriber cloud_sub_, odom_sub_;
  double initial_base_height_{0.53}, ground_min_drop_{0.25};
  double max_speed_{2}, max_angular_speed_{3}, max_gap_{2}, max_age_{0.75};
  double max_recovery_displacement_{0.75}, max_recovery_rotation_{1};
  bool align_ground_{true}, validate_lidar_extrinsics_{false};
  std::string imu_frame_;
  std::optional<Mat4> anchor_, imu_base_;
  std::optional<std::pair<ros::Time, Mat4>> previous_;
  std::optional<Recovery> recovery_;
  sensor_msgs::PointCloud2ConstPtr ground_cloud_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "qdog_fastlio_odom");
  try {
    FastlioOdom node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
