#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <sstream>
#include <string>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/transform_listener.h>

#include <qdog_lidar_bridge/saved_map_registration.hpp>

namespace {

Eigen::Matrix4f toMatrix(const geometry_msgs::Transform &transform) {
  Eigen::Quaternionf rotation(transform.rotation.w, transform.rotation.x,
                              transform.rotation.y, transform.rotation.z);
  if (!std::isfinite(rotation.norm()) || std::abs(rotation.norm() - 1.0f) > 0.05f) {
    throw std::runtime_error("invalid odom<-camera_init quaternion");
  }
  const Eigen::Vector3f position(transform.translation.x, transform.translation.y,
                                 transform.translation.z);
  if (!position.allFinite()) throw std::runtime_error("invalid odom<-camera_init translation");
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix.block<3, 3>(0, 0) = rotation.normalized().toRotationMatrix();
  matrix.block<3, 1>(0, 3) = position;
  return matrix;
}

std::string matrixRow(const Eigen::Matrix4f &matrix) {
  std::ostringstream out;
  out.precision(9);
  out << '[';
  for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) {
    if (r || c) out << ", ";
    out << matrix(r, c);
  }
  out << ']';
  return out.str();
}

bool writeResult(const std::string &output_file,
                 const pcl::PointCloud<pcl::PointXYZI> &localization_reference,
                 const pcl::PointCloud<pcl::PointXYZI> &planning_map,
                 const qdog_lidar_bridge::RegistrationResult &registration,
                 const Eigen::Matrix4f &odom_from_saved,
                 const std::string &source_path,
                 const std::string &planning_source_path) {
  namespace fs = std::filesystem;
  fs::path output(output_file);
  fs::path folder = output.parent_path();
  const fs::path prior_path = folder / "localization_prior.pcd";
  if (prior_path == output) {
    ROS_ERROR("Registered map and localization prior need distinct output files");
    return false;
  }
  std::error_code error;
  fs::create_directories(folder, error);
  if (error) { ROS_ERROR("Cannot create registered map directory: %s", error.message().c_str()); return false; }
  auto temp = output;
  temp += ".tmp";
  auto prior_temp = prior_path;
  prior_temp += ".tmp";
  const fs::path metadata_temp = folder / "registration.yaml.tmp";
  // PCL opens the temporary PCD paths for writing. Refuse any old file or
  // symlink there, including a dangling symlink, before PCL can follow it.
  for (const auto &candidate : {temp, prior_temp, metadata_temp}) {
    const auto status = fs::symlink_status(candidate, error);
    if (error && error != std::errc::no_such_file_or_directory) {
      ROS_ERROR("Cannot inspect temporary map path %s: %s", candidate.c_str(), error.message().c_str());
      return false;
    }
    error.clear();
    if (status.type() != fs::file_type::not_found) {
      ROS_ERROR("Temporary map path already exists: %s", candidate.c_str());
      return false;
    }
  }
  auto prepared = qdog_lidar_bridge::prepareMaps(localization_reference, planning_map,
                                                odom_from_saved, registration.saved_from_live);
  const auto &registered = prepared.registered;
  const auto &localization_prior = prepared.localization_prior;
  if (localization_prior.empty()) {
    ROS_ERROR("Localization prior is empty after downsampling");
    return false;
  }
  try {
    if (pcl::io::savePCDFileBinary(temp.string(), registered) != 0) {
      ROS_ERROR("PCD write failed: %s", temp.c_str());
      return false;
    }
    if (pcl::io::savePCDFileBinary(prior_temp.string(), localization_prior) != 0) {
      ROS_ERROR("Localization prior write failed: %s", prior_temp.c_str());
      fs::remove(temp);
      return false;
    }
  } catch (const std::exception &exception) {
    ROS_ERROR("Registered map or prior write failed: %s", exception.what());
    fs::remove(temp);
    fs::remove(prior_temp);
    return false;
  }
  const fs::path metadata_path = folder / "registration.yaml";
  {
    std::ofstream metadata(metadata_temp);
    metadata << "frame_id: odom\n"
             << "source_map: " << std::quoted(source_path) << '\n'
             << "localization_reference_points: " << localization_reference.size() << '\n'
             << "planning_map_source: " << std::quoted(planning_source_path) << '\n'
             << "planning_map_frame_id: reference_camera_init\n"
             << "planning_map_points: " << planning_map.size() << '\n'
             << "registered_map: " << std::quoted(output.string()) << '\n'
             << "localization_prior: " << std::quoted(prior_path.string()) << '\n'
             << "localization_prior_frame_id: camera_init\n"
             << "points: " << registered.size() << '\n'
             << "localization_prior_points: " << localization_prior.size() << '\n'
             << "localization_prior_voxel_size_m: 0.25\n"
             << "fitness_m2: " << registration.fitness_m2 << '\n'
             << "overlap: " << registration.overlap << '\n'
             << "source_structure_points: " << registration.source_structure_points << '\n'
             << "target_structure_points: " << registration.target_structure_points << '\n'
             << "saved_from_live_camera_init: " << matrixRow(registration.saved_from_live) << '\n'
             << "live_camera_init_from_saved_camera_init: "
             << matrixRow(qdog_lidar_bridge::liveFromSaved(registration.saved_from_live)) << '\n'
             << "odom_from_saved_camera_init: " << matrixRow(odom_from_saved) << '\n';
    metadata.close();
    if (!metadata) {
      ROS_ERROR("Registration metadata write failed");
      fs::remove(temp);
      fs::remove(prior_temp);
      return false;
    }
  }
  // The metadata is installed last: callers start navigation only after this
  // node succeeds and both maps belong to the same registration result.
  fs::rename(prior_temp, prior_path, error);
  if (error) {
    ROS_ERROR("Localization prior install failed: %s", error.message().c_str());
    fs::remove(temp);
    fs::remove(prior_temp);
    fs::remove(metadata_temp);
    return false;
  }
  fs::rename(temp, output, error);
  if (error) {
    ROS_ERROR("Registered map install failed: %s", error.message().c_str());
    fs::remove(temp);
    fs::remove(prior_path);
    fs::remove(metadata_temp);
    return false;
  }
  fs::rename(metadata_temp, metadata_path, error);
  if (error) {
    ROS_ERROR("Registration metadata install failed: %s", error.message().c_str());
    fs::remove(prior_path);
    fs::remove(output);
    fs::remove(metadata_temp);
    return false;
  }
  ROS_INFO("Registered %zu planning points into odom at %s; localization prior %zu points "
           "from reference %zu points at %s (overlap %.3f, RMS %.3f m)",
           registered.size(), output.c_str(), localization_prior.size(), localization_reference.size(),
           prior_path.c_str(),
           registration.overlap, std::sqrt(registration.fitness_m2));
  return true;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "register_saved_map");
  ros::NodeHandle node;
  ros::NodeHandle parameters("~");
  std::string source_file, planning_file, output_file, cloud_topic;
  double timeout_s;
  parameters.param<std::string>("map_file", source_file, "");
  parameters.param<std::string>("planning_map_file", planning_file, "");
  parameters.param<std::string>("output_file", output_file, "");
  parameters.param<std::string>("cloud_topic", cloud_topic, "/Laser_map");
  parameters.param<double>("timeout_s", timeout_s, 45.0);
  if (source_file.empty() || output_file.empty() || !std::filesystem::path(source_file).is_absolute() ||
      (!planning_file.empty() && !std::filesystem::path(planning_file).is_absolute()) ||
      !std::filesystem::path(output_file).is_absolute() || timeout_s <= 0) {
    ROS_ERROR("Provide absolute ~map_file, optional absolute ~planning_map_file, absolute ~output_file and positive ~timeout_s");
    return 2;
  }
  const auto raw_path = std::filesystem::path(source_file).lexically_normal();
  const auto planning_path = planning_file.empty() ? raw_path : std::filesystem::path(planning_file).lexically_normal();
  const auto derived_path = std::filesystem::path(output_file).lexically_normal();
  const auto prior_path = (derived_path.parent_path() / "localization_prior.pcd").lexically_normal();
  const auto metadata_path = derived_path.parent_path() / "registration.yaml";
  const auto aliases_input = [&raw_path, &planning_path](const std::filesystem::path &candidate) {
    return qdog_lidar_bridge::aliasesExistingPath(raw_path, candidate) ||
           qdog_lidar_bridge::aliasesExistingPath(planning_path, candidate);
  };
  if (aliases_input(derived_path) || aliases_input(prior_path) || aliases_input(metadata_path)) {
    ROS_ERROR("Registered output must not replace either input map");
    return 2;
  }
  pcl::PointCloud<pcl::PointXYZI> saved;
  if (pcl::io::loadPCDFile(source_file, saved) != 0 || !qdog_lidar_bridge::validSavedMap(saved)) {
    ROS_ERROR("Saved map missing, too sparse/large, or has non-finite points: %s", source_file.c_str());
    return 3;
  }
  pcl::PointCloud<pcl::PointXYZI> planning_storage;
  const auto *planning_map = &saved;
  if (planning_path != raw_path) {
    if (pcl::io::loadPCDFile(planning_file, planning_storage) != 0 ||
        !qdog_lidar_bridge::validSavedMap(planning_storage)) {
      ROS_ERROR("Planning map missing, too sparse/large, or has non-finite points: %s", planning_file.c_str());
      return 3;
    }
    planning_map = &planning_storage;
  }
  qdog_lidar_bridge::Cloud saved_xyz;
  saved_xyz.reserve(saved.size());
  for (const auto &point : saved.points) {
    saved_xyz.push_back(qdog_lidar_bridge::Point(point.x, point.y, point.z));
  }
  if (qdog_lidar_bridge::structureCloud(saved_xyz)->size() < 100) {
    ROS_ERROR("Saved map lacks sufficient elevated structure for registration");
    return 3;
  }

  const auto folder = derived_path.parent_path();
  std::filesystem::create_directories(folder);
  const auto status_path = folder / "registration_status.json";
  const auto command_path = folder / "relocalization_command.json";
  const auto began = std::chrono::steady_clock::now();
  auto nowSeconds = [&]() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  };
  auto numeric = [](double value) {
    if (!std::isfinite(value)) return std::string("null");
    std::ostringstream stream; stream << std::setprecision(9) << value; return stream.str();
  };
  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener(buffer);
  std::mutex cloud_mutex;
  sensor_msgs::PointCloud2ConstPtr latest;
  auto subscription = node.subscribe<sensor_msgs::PointCloud2>(
      cloud_topic, 1, [&](const sensor_msgs::PointCloud2ConstPtr &message) {
        std::lock_guard<std::mutex> guard(cloud_mutex); latest = message;
      });
  ros::AsyncSpinner spinner(1);
  spinner.start();
  using qdog_lidar_bridge::RegistrationResult;
  using qdog_lidar_bridge::RegistrationOptions;
  RegistrationResult match;
  std::string stage = "needs_input", reason, last_command, candidate_id;
  unsigned attempt = 0, candidate_sequence = 0;
  double search_started = nowSeconds(), last_attempt = -1e9, last_status = -1e9;
  ros::Time observation_after;
  bool manual = false;
  double seed_x = 0, seed_y = 0, seed_yaw = 0, seed_z = 0;
  bool has_seed_z = false;
  bool needs_input = true, scanning = false, reviewing = false;
  Eigen::Matrix4f odom_from_live = Eigen::Matrix4f::Identity();
  auto currentCloud = [&]() {
    std::lock_guard<std::mutex> guard(cloud_mutex); return latest;
  };
  auto robotInSaved = [&]() {
    const auto dynamic = buffer.lookupTransform("odom", "base_link", ros::Time(0));
    const double age = (ros::Time::now() - dynamic.header.stamp).toSec();
    if (age < -0.1 || age > 1.0) throw std::runtime_error("local odometry stale");
    return (match.saved_from_live * odom_from_live.inverse() * toMatrix(dynamic.transform)).eval();
  };
  auto publish = [&]() {
    std::ostringstream out;
    out << "{\"stage\":" << std::quoted(stage) << ",\"reason\":" << std::quoted(reason)
        << ",\"elapsed_s\":" << numeric(nowSeconds() - search_started)
        << ",\"attempt\":" << attempt
        << ",\"source_structure_points\":" << match.source_structure_points
        << ",\"target_structure_points\":" << match.target_structure_points
        << ",\"overlap\":" << numeric(match.overlap)
        << ",\"rms_m\":" << numeric(std::sqrt(match.fitness_m2))
        << ",\"candidates\":" << match.candidates
        << ",\"score\":" << numeric(match.score)
        << ",\"runner_up_score\":" << numeric(match.runner_up_score)
        << ",\"last_command_id\":" << std::quoted(last_command);
    if (reviewing && !candidate_id.empty()) {
      try {
        const Eigen::Matrix4f body = robotInSaved();
        out << ",\"candidate\":{\"id\":" << std::quoted(candidate_id)
            << ",\"robot_pose_map\":{\"x\":" << numeric(body(0,3))
            << ",\"y\":" << numeric(body(1,3)) << ",\"z\":" << numeric(body(2,3))
            << ",\"yaw\":" << numeric(std::atan2(body(1,0),body(0,0)))
            << ",\"frame\":\"camera_init\"}"
            << ",\"saved_from_live_camera_init\":" << matrixRow(match.saved_from_live)
            << ",\"odom_from_saved_camera_init\":"
            << matrixRow(qdog_lidar_bridge::odomFromSaved(odom_from_live, match.saved_from_live)) << '}';
      } catch (const std::exception &) {
        // A candidate is never offered without fresh local robot feedback.
        // Keep waiting, rather than substituting simulation truth.
      }
    }
    out << '}';
    const auto temporary = folder / "registration_status.json.tmp";
    std::ofstream file(temporary); file << out.str(); file.close();
    if (!file) throw std::runtime_error("Cannot write relocalization status");
    std::filesystem::rename(temporary, status_path);
    last_status = nowSeconds();
  };
  auto resetSearch = [&]() {
    match = RegistrationResult(); candidate_id.clear();
    needs_input = scanning = reviewing = false;
    search_started = nowSeconds(); last_attempt = -1e9;
    observation_after = ros::Time::now();
    stage = "waiting_cloud"; reason.clear(); publish();
  };
  auto medianHeight = [](const qdog_lidar_bridge::Cloud &cloud) {
    std::vector<float> values; values.reserve(cloud.size());
    for (const auto &point : cloud) if (std::isfinite(point.z)) values.push_back(point.z);
    if (values.empty()) return 0.0f;
    const auto middle = values.begin() + values.size()/2;
    std::nth_element(values.begin(), middle, values.end()); return *middle;
  };
  publish();
  ros::WallRate loop(10);
  while (ros::ok()) {
    boost::property_tree::ptree command;
    bool have_command = false;
    try {
      if (std::filesystem::exists(command_path)) {
        boost::property_tree::read_json(command_path.string(), command);
        have_command = !command.get<std::string>("command_id", "").empty() &&
                       command.get<std::string>("command_id") != last_command;
      }
    } catch (const std::exception &exception) {
      ROS_WARN_THROTTLE(2.0, "Cannot read relocalization command: %s", exception.what());
    }
    if (have_command) {
      const auto op = command.get<std::string>("op", "");
      last_command = command.get<std::string>("command_id");
      if (op == "confirm" && reviewing &&
          command.get<std::string>("candidate_id", "") == candidate_id) {
        try {
          const auto cloud = currentCloud();
          if (!cloud) throw std::runtime_error("live point cloud missing");
          const double cloud_age = (ros::Time::now() - cloud->header.stamp).toSec();
          if (cloud_age < -0.1 || cloud_age > 2.0)
            throw std::runtime_error("live point cloud stale");
          (void)robotInSaved();
          const auto transformed = qdog_lidar_bridge::odomFromSaved(odom_from_live, match.saved_from_live);
          if (!writeResult(output_file, saved, *planning_map, match, transformed,
                           source_file, planning_file.empty() ? source_file : planning_file)) return 4;
          stage = "confirmed"; reason.clear(); publish();
          ROS_INFO("Saved-map global candidate %s confirmed by operator; prior may now load", candidate_id.c_str());
          return 0;
        } catch (const std::exception &exception) {
          ROS_WARN("Candidate cannot be confirmed: %s", exception.what());
          reviewing = false; needs_input = true; candidate_id.clear();
          stage = "needs_input"; reason = "pose_unavailable"; publish();
        }
      } else if (op == "reject" || op == "scan_abort" || op == "retry") {
        reviewing = scanning = false; needs_input = true; candidate_id.clear();
        stage = "needs_input";
        reason = op == "reject" ? "operator_rejected" : op == "scan_abort" ? "scan_aborted" : "";
        publish();
      } else if (op == "scan_start") {
        reviewing = needs_input = false; scanning = true; candidate_id.clear();
        stage = "scanning"; reason.clear(); publish();
      } else if ((op == "scan_complete" && scanning) || op == "manual_seed") {
        manual = op == "manual_seed";
        if (manual) {
          try {
            seed_x = command.get<double>("seed.x"); seed_y = command.get<double>("seed.y");
            seed_yaw = command.get<double>("seed.yaw");
            has_seed_z = bool(command.get_optional<double>("seed.z"));
            seed_z = command.get<double>("seed.z", 0.0);
            if (command.get<std::string>("seed.frame") != "camera_init" ||
                !std::isfinite(seed_x) || !std::isfinite(seed_y) || !std::isfinite(seed_yaw) ||
                !std::isfinite(seed_z)) throw std::runtime_error("invalid manual seed");
          } catch (const std::exception &) {
            needs_input = true; reviewing = scanning = false; stage = "needs_input";
            reason = "invalid_seed"; publish(); loop.sleep(); continue;
          }
        }
        resetSearch();
      } else {
        // Commands are consumed once; a stale candidate cannot authorize a new one.
        publish();
      }
    }
    if (reviewing || scanning || needs_input) {
      if (nowSeconds() - last_status > 0.5) publish();
      loop.sleep(); continue;
    }
    if (nowSeconds() - search_started >= timeout_s) {
      needs_input = true; stage = "needs_input";
      if (reason.empty() || reason == "cancelled") reason = "timeout";
      publish();
      ROS_WARN("Global relocalization needs operator input: %s (overlap %.3f, RMS %.3f m)",
               reason.c_str(), match.overlap, std::sqrt(match.fitness_m2));
      continue;
    }
    const auto cloud = currentCloud();
    if (!cloud || cloud->header.frame_id != "camera_init" || cloud->width * cloud->height < 3000) {
      stage = "waiting_cloud";
      if (nowSeconds() - last_status > 0.5) publish();
      loop.sleep(); continue;
    }
    const double stamp = cloud->header.stamp.toSec();
    const double age = (ros::Time::now() - cloud->header.stamp).toSec();
    if (cloud->header.stamp <= observation_after || stamp <= last_attempt + 1.5 ||
        age < -0.10 || age > 2.0) { loop.sleep(); continue; }
    geometry_msgs::TransformStamped transform;
    try {
      transform = buffer.lookupTransform("odom", "camera_init", ros::Time(0));
      odom_from_live = toMatrix(transform.transform);
      (void)buffer.lookupTransform("odom", "base_link", ros::Time(0));
    } catch (const tf2::TransformException &exception) {
      stage = "waiting_cloud";
      ROS_WARN_THROTTLE(2.0, "Waiting for local odometry/TF: %s", exception.what());
      if (nowSeconds() - last_status > 0.5) publish();
      loop.sleep(); continue;
    }
    last_attempt = stamp; ++attempt;
    qdog_lidar_bridge::Cloud live_xyz;
    pcl::fromROSMsg(*cloud, live_xyz);
    // Keep the exact observation for offline diagnosis, including rejected results.
    pcl::io::savePCDFileBinary((folder / "live_snapshot.pcd").string(), live_xyz);
    RegistrationOptions options;
    options.max_seconds = std::min(20.0, timeout_s - (nowSeconds() - search_started));
    options.cancelled = []() { return !ros::ok(); };
    options.progress = [&](const RegistrationResult &progress) {
      match = progress; stage = progress.stage; reason = progress.reason; publish();
    };
    if (manual) {
      try {
        const auto body_transform = buffer.lookupTransform("odom", "base_link", ros::Time(0));
        const Eigen::Matrix4f live_from_body = odom_from_live.inverse() * toMatrix(body_transform.transform);
        // The clouds are gravity aligned; the robot itself may be pitched on
        // terrain. A user-supplied heading constrains yaw, not body roll/pitch.
        const double live_yaw = std::atan2(live_from_body(1,0), live_from_body(0,0));
        Eigen::Matrix4f saved_from_live_seed = Eigen::Matrix4f::Identity();
        saved_from_live_seed.block<3,3>(0,0) =
            Eigen::AngleAxisf(seed_yaw - live_yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
        const Eigen::Vector3f rotated_body = saved_from_live_seed.block<3,3>(0,0) * live_from_body.block<3,1>(0,3);
        saved_from_live_seed(0,3) = seed_x - rotated_body.x();
        saved_from_live_seed(1,3) = seed_y - rotated_body.y();
        saved_from_live_seed(2,3) = has_seed_z ? seed_z - live_from_body(2,3) :
            medianHeight(saved_xyz) - medianHeight(live_xyz);
        options.has_initial_guess = true;
        options.initial_guess = saved_from_live_seed;
      } catch (const std::exception &) {
        stage = "waiting_cloud"; reason = "pose_unavailable"; publish(); loop.sleep(); continue;
      }
    }
    match = qdog_lidar_bridge::registerMaps(saved_xyz, live_xyz, 100, options);
    stage = match.stage; reason = match.reason;
    ROS_INFO("Global registration candidate: attempt %u, structure %zu/%zu, overlap %.3f, RMS %.3f m, "
             "score %.3f, runner-up %.3f, candidates %zu, accepted=%d, reason=%s",
             attempt, match.source_structure_points, match.target_structure_points, match.overlap,
             std::sqrt(match.fitness_m2), match.score, match.runner_up_score, match.candidates,
             match.accepted, reason.c_str());
    if (match.accepted) {
      candidate_id = "candidate_" + std::to_string(++candidate_sequence);
      reviewing = true; stage = "reviewing"; reason.clear(); publish();
      ROS_INFO("Global relocalization candidate ready for operator review: %s", candidate_id.c_str());
    } else {
      // Each operator choice authorizes one registration attempt. A failed
      // match must not restart a whole-map search without another choice.
      needs_input = true; stage = "needs_input"; publish();
    }
    loop.sleep();
  }
  return 130;
}
