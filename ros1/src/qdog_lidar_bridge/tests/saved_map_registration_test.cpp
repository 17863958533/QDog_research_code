#include <qdog_lidar_bridge/saved_map_registration.hpp>

#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <iostream>
#include <unistd.h>

#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>

namespace {

Eigen::Matrix4f pose(float x, float y, float z, float yaw) {
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform.block<3, 3>(0, 0) = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  transform.block<3, 1>(0, 3) = Eigen::Vector3f(x, y, z);
  return transform;
}

qdog_lidar_bridge::Cloud makeMap() {
  qdog_lidar_bridge::Cloud cloud;
  std::mt19937 engine(17);
  std::uniform_real_distribution<float> range(-6.0f, 6.0f);
  std::uniform_real_distribution<float> height(0.3f, 1.7f);
  for (int i = 0; i < 1800; ++i) cloud.push_back({range(engine), range(engine), -1.0f});
  const float x_centers[] = {3.0f, -1.5f, 1.2f, 5.0f, -4.0f, 0.2f};
  const float y_centers[] = {1.0f, 3.5f, -4.0f, -2.0f, -3.0f, 6.0f};
  for (int i = 0; i < 3000; ++i) {
    const int shape = i % 6;
    const float x = x_centers[shape];
    const float y = y_centers[shape];
    cloud.push_back({x + 0.6f * range(engine) / 6.0f,
                     y + 0.3f * range(engine) / 6.0f,
                     -1.0f + height(engine)});
  }
  return cloud;
}

}  // namespace

int main(int argc, char **argv) {
  using namespace qdog_lidar_bridge;
  pcl::PointCloud<pcl::PointXYZI> input_check;
  input_check.resize(1000);
  for (auto &point : input_check.points) {
    point.x = point.y = point.z = point.intensity = 0.0f;
  }
  assert(validSavedMap(input_check));
  input_check[5].x = std::numeric_limits<float>::quiet_NaN();
  assert(!validSavedMap(input_check));
  input_check[5].x = 0.0f;
  input_check[5].intensity = std::numeric_limits<float>::infinity();
  assert(!validSavedMap(input_check));
  input_check[5].intensity = 0.0f;
  assert(!validSavedMap(input_check, 999));

  const Cloud saved = makeMap();
  const Eigen::Matrix4f saved_from_live = pose(0.21f, -0.12f, 0.06f, 0.04f);
  Cloud live;
  pcl::transformPointCloud(saved, live, saved_from_live.inverse());
  const auto match = registerMaps(saved, live);
  assert(match.accepted);
  assert(match.source_structure_points > 100);
  assert(match.overlap > 0.8);
  assert((match.saved_from_live - saved_from_live).norm() < 0.10f);

  // A relocalization attempt may start far away and face any yaw. The result
  // is still the same saved<-live frame transform consumed by navigation.
  for (const auto &expected : {pose(5.6f, -7.2f, 0.55f, float(M_PI / 2)),
                               pose(-8.0f, 4.5f, 1.15f, float(M_PI)),
                               pose(12.3f, -6.0f, -0.7f, float(-M_PI / 2))}) {
    Cloud moved;
    pcl::transformPointCloud(saved, moved, expected.inverse());
    const auto global = registerMaps(saved, moved);
    if (!global.accepted) std::cerr << "global failure: " << global.reason << " "
                                    << global.overlap << " " << global.score << '\n';
    assert(global.accepted);
    assert((global.saved_from_live - expected).norm() < 0.35f);
  }

  Cloud partial;
  for (const auto &point : saved) if (point.x > 0.0f) partial.push_back(point);
  Cloud partial_live;
  const auto partial_expected = pose(7.0f, -5.0f, 0.4f, float(M_PI / 2));
  pcl::transformPointCloud(partial, partial_live, partial_expected.inverse());
  const auto partial_result = registerMaps(saved, partial_live);
  if (!partial_result.accepted) std::cerr << "partial failure: " << partial_result.reason
                                          << " " << partial_result.overlap << " structure "
                                          << partial_result.source_structure_points << "/"
                                          << partial_result.target_structure_points << '\n';
  assert(partial_result.accepted);
  assert((partial_result.saved_from_live - partial_expected).norm() < 0.4f);

  RegistrationOptions guided;
  guided.has_initial_guess = true;
  guided.initial_guess = pose(8.0f, -4.0f, 0.0f, float(M_PI / 2) + .1f);
  const auto guided_result = registerMaps(saved, partial_live, 100, guided);
  assert(guided_result.accepted);
  assert((guided_result.saved_from_live - partial_expected).norm() < 0.4f);

  // Optional real saved-map crop: an exact 8,-6,0.4,+90 degree transform
  // generated from the saved map. Repeated terrain must not be falsely
  // accepted at a different location; a human's approximate hint must work.
  if (argc == 3) {
    Cloud real_saved, real_crop;
    assert(pcl::io::loadPCDFile(argv[1], real_saved) == 0);
    assert(pcl::io::loadPCDFile(argv[2], real_crop) == 0);
    const auto expected = pose(8.0f, -6.0f, 0.4f, float(M_PI / 2));
    const auto automatic = registerMaps(real_saved, real_crop);
    assert(!automatic.accepted ||
           (automatic.saved_from_live - expected).norm() < 0.35f);
    for (const auto &hint : {pose(9.0f, -5.0f, 0.1f, float(M_PI * 110 / 180)),
                             pose(7.2f, -5.7f, 0.0f, float(M_PI * 80 / 180)),
                             pose(10.0f, -4.0f, 0.0f, float(M_PI * 120 / 180))}) {
      RegistrationOptions inexact;
      inexact.has_initial_guess = true;
      inexact.initial_guess = hint;
      const auto result = registerMaps(real_saved, real_crop, 100, inexact);
      assert(result.accepted);
      assert((result.saved_from_live - expected).norm() < 0.10f);
      assert(result.raw_overlap > 0.9);
    }
  }

  Cloud repeated = saved;
  for (const auto &point : saved) repeated.push_back({point.x + 18.0f, point.y, point.z});
  const auto ambiguous = registerMaps(repeated, saved);
  assert(!ambiguous.accepted && ambiguous.reason == "ambiguous");

  RegistrationOptions cancelled;
  cancelled.cancelled = [] { return true; };
  assert(registerMaps(saved, saved, 100, cancelled).reason == "cancelled");
  RegistrationOptions timed;
  timed.max_seconds = 1e-9;
  assert(registerMaps(saved, saved, 100, timed).reason == "timeout");

  const Eigen::Matrix4f odom_from_live = pose(1.0f, -0.4f, 0.7f, -0.1f);
  const Eigen::Vector4f old_point(3.0f, -1.0f, 0.5f, 1.0f);
  const Eigen::Vector4f new_point = odomFromSaved(odom_from_live, saved_from_live) * old_point;
  assert((new_point - odom_from_live * saved_from_live.inverse() * old_point).norm() < 1e-5f);
  const Eigen::Vector4f live_point = liveFromSaved(saved_from_live) * old_point;
  assert((saved_from_live * live_point - old_point).norm() < 1e-5f);
  assert((odom_from_live * live_point - new_point).norm() < 1e-5f);

  pcl::PointCloud<pcl::PointXYZI> reference_points, planning_points;
  auto add = [](pcl::PointCloud<pcl::PointXYZI> &cloud, float x) {
    pcl::PointXYZI point;
    point.x = x;
    point.y = point.z = point.intensity = 0.0f;
    cloud.push_back(point);
  };
  add(reference_points, 0.0f);
  add(reference_points, 1.0f);
  add(planning_points, 10.0f);
  add(planning_points, 11.0f);
  const auto outputs = prepareMaps(reference_points, planning_points, pose(1.0f, 2.0f, 0.0f, 0.0f),
                                   pose(0.2f, 0.0f, 0.0f, 0.0f));
  assert(outputs.registered.size() == 2);
  assert(std::abs(outputs.registered[0].x - 11.0f) < 1e-5f);
  assert(std::abs(outputs.registered[0].y - 2.0f) < 1e-5f);
  assert(outputs.localization_prior.size() == 2);
  assert(std::abs(outputs.localization_prior[0].x + 0.2f) < 1e-5f);
  assert(std::abs(outputs.localization_prior[1].x - 0.8f) < 1e-5f);

  const auto directory = std::filesystem::temp_directory_path() /
                         ("qdog-map-alias-test-" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  const auto planning_input = directory / "planning.pcd";
  const auto aliased_output = directory / "registered_map.pcd";
  { std::ofstream file(planning_input); file << "test"; }
  std::filesystem::create_hard_link(planning_input, aliased_output);
  assert(aliasesExistingPath(planning_input, aliased_output));
  assert(!aliasesExistingPath(directory / "reference.pcd", aliased_output));
  std::filesystem::remove_all(directory);

  Cloud far_start;
  pcl::transformPointCloud(saved, far_start, pose(18.0f, 0.0f, 0.0f, 0.0f));
  const auto far_match = registerMaps(saved, far_start);
  assert(far_match.accepted);
  assert(std::abs(far_match.saved_from_live(0, 3) + 18.0f) < 0.3f);
  const Cloud flat_only = [] {
    Cloud cloud;
    for (int i = 0; i < 1000; ++i) cloud.push_back({float(i % 50) * .1f, float(i / 50) * .1f, -1.0f});
    return cloud;
  }();
  assert(!registerMaps(flat_only, flat_only).accepted);

  Cloud floor_and_wall;
  for (int i = 0; i < 1200; ++i) {
    const float y = static_cast<float>(i % 120) * 0.1f - 6.0f;
    floor_and_wall.push_back({static_cast<float>(i / 120) * .6f - 3.0f, y, -1.0f});
    floor_and_wall.push_back({0.0f, y, -0.6f + static_cast<float>(i / 120) * .12f});
  }
  assert(!registerMaps(floor_and_wall, floor_and_wall).accepted);
}
