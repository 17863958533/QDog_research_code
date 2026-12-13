#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <yaml-cpp/yaml.h>

namespace qdog_lidar_bridge {

struct RelocalizationProfile {
  float min_crop_m, max_crop_m, padding_m;
  float coarse_voxel_m, medium_voxel_m, fine_voxel_m;
  float coarse_distance_m, expanded_distance_m, medium_distance_m, fine_distance_m;
  int fine_top_k, max_coarse_trials, budget_ms, context_rings;
  bool remove_ceiling;
};

inline RelocalizationProfile relocalization_profile(const std::string &scene,
                                                    const std::string &mode,
                                                    const std::string &path) {
  const bool indoor = scene == "indoor";
  RelocalizationProfile profile = indoor
      ? RelocalizationProfile{8.f, 24.f, 2.5f, 0.55f, 0.20f, 0.12f,
                              3.5f, 6.f, 1.2f, 0.45f, 3, 16, 8000, 12, true}
      : RelocalizationProfile{14.f, 40.f, 4.5f, 0.55f, 0.20f, 0.12f,
                              3.5f, 6.f, 1.2f, 0.45f, 3, 16, 8000, 20, false};
  if (mode == "tracking") {
    // Tracking verifies the previous lock through the existing local search.
    profile.coarse_voxel_m = 0.55f;
    profile.coarse_distance_m = 3.5f;
    profile.medium_distance_m = 1.2f;
    profile.fine_top_k = 1;
    profile.max_coarse_trials = 1;
    profile.budget_ms = 6000;
    return profile;
  }
  if (path.empty()) return profile;

  const YAML::Node config = YAML::LoadFile(path)[scene];
  if (!config || !config.IsMap()) throw std::runtime_error("missing relocalization scene profile");
  auto read = [&](const char *key, auto &value, auto minimum, auto maximum) {
    using Value = std::decay_t<decltype(value)>;
    if (!config[key]) return;
    const Value parsed = config[key].as<Value>();
    if (!std::isfinite(parsed) || parsed < minimum || parsed > maximum)
      throw std::runtime_error(std::string("invalid relocalization parameter: ") + key);
    value = parsed;
  };
  read("crop_min_m", profile.min_crop_m, 3.f, 40.f);
  read("crop_max_m", profile.max_crop_m, 3.f, 60.f);
  read("crop_padding_m", profile.padding_m, 0.f, 10.f);
  read("coarse_voxel_m", profile.coarse_voxel_m, 0.15f, 1.f);
  read("medium_voxel_m", profile.medium_voxel_m, 0.08f, 0.5f);
  read("fine_voxel_m", profile.fine_voxel_m, 0.06f, 0.30f);
  read("coarse_distance_m", profile.coarse_distance_m, 0.5f, 6.f);
  read("expanded_distance_m", profile.expanded_distance_m, 0.5f, 6.f);
  read("medium_distance_m", profile.medium_distance_m, 0.3f, 2.f);
  read("fine_distance_m", profile.fine_distance_m, 0.2f, 0.8f);
  read("fine_top_k", profile.fine_top_k, 1, 3);
  read("max_coarse_trials", profile.max_coarse_trials, 1, 24);
  read("budget_ms", profile.budget_ms, 1000, 9500);
  read("context_rings", profile.context_rings, 1, 20);
  if (config["remove_ceiling"]) profile.remove_ceiling = config["remove_ceiling"].as<bool>();
  if (profile.min_crop_m > profile.max_crop_m ||
      profile.coarse_voxel_m < profile.medium_voxel_m ||
      profile.medium_voxel_m < profile.fine_voxel_m ||
      profile.expanded_distance_m < profile.coarse_distance_m ||
      profile.coarse_distance_m < profile.medium_distance_m ||
      profile.medium_distance_m < profile.fine_distance_m)
    throw std::runtime_error("inconsistent relocalization profile");
  return profile;
}

}  // namespace qdog_lidar_bridge
