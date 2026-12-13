#pragma once

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace qdog_lidar_bridge {

struct ContextCandidate {
  double x, y, yaw;
  std::size_t index;
  float full_score;
  std::optional<float> observed_score;
  std::optional<double> alternate_yaw;
};

struct ContextSearchDiagnostics {
  int places = 0;
  int query_bins = 0;
  int query_sectors = 0;
};

namespace relocalization_context_detail {

constexpr int kRings = 20;
constexpr int kSectors = 60;
constexpr int kRowWidth = 2 + kRings * kSectors;
constexpr std::size_t kMaxPlaces = 600;
constexpr double kRadius = 30.0;
constexpr double kFullTurn = 6.28318530717958647692;

inline std::vector<float> read_bank(const std::string &path) {
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                "The Scan Context bank uses IEEE-754 float32");
  constexpr std::streamoff row_bytes = kRowWidth * sizeof(float);
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  const std::streamoff size = input.tellg();
  if (size < 0 || size % row_bytes != 0 ||
      size / row_bytes > static_cast<std::streamoff>(kMaxPlaces)) {
    throw std::runtime_error("Invalid Scan Context bank size: " + path);
  }
  if (size == 0) return {};
  std::vector<float> rows(static_cast<std::size_t>(size) / sizeof(float));
  input.seekg(0);
  if (!input.read(reinterpret_cast<char *>(rows.data()), size)) {
    throw std::runtime_error("Cannot read Scan Context bank: " + path);
  }
  for (float &value : rows) {
    const auto *bytes = reinterpret_cast<const unsigned char *>(&value);
    const std::uint32_t bits = static_cast<std::uint32_t>(bytes[0]) |
        (static_cast<std::uint32_t>(bytes[1]) << 8) |
        (static_cast<std::uint32_t>(bytes[2]) << 16) |
        (static_cast<std::uint32_t>(bytes[3]) << 24);
    std::memcpy(&value, &bits, sizeof(value));
    if (!std::isfinite(value)) {
      throw std::runtime_error("Non-finite value in Scan Context bank: " + path);
    }
  }
  return rows;
}

}  // namespace relocalization_context_detail

inline std::vector<ContextCandidate> scan_context_candidates(
    const pcl::PointCloud<pcl::PointXYZI> &structured_cloud,
    double origin_x, double origin_y, const std::string &bank_path, int rings,
    ContextSearchDiagnostics &diagnostics) {
  using namespace relocalization_context_detail;
  if (rings < 1 || rings > kRings || !std::isfinite(origin_x) || !std::isfinite(origin_y)) {
    throw std::runtime_error("Invalid Scan Context query parameters");
  }
  const std::vector<float> bank = read_bank(bank_path);
  diagnostics.places = static_cast<int>(bank.size() / kRowWidth);
  if (bank.empty()) return {};

  // MapStore v2 uses maximum ground-frame height in 20 rings and 60 sectors.
  // Cropping the descriptor masks its outer rings without changing bin sizes.
  const int width = rings * kSectors;
  Eigen::VectorXf query = Eigen::VectorXf::Zero(width);
  std::array<bool, kSectors> occupied{};
  for (const auto &point : structured_cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    const double x = point.x - origin_x;
    const double y = point.y - origin_y;
    const double radius = std::hypot(x, y);
    if (radius <= 0.3 || radius >= kRadius) continue;
    const int ring = std::min(kRings - 1, static_cast<int>(radius / kRadius * kRings));
    if (ring >= rings) continue;
    double angle = std::atan2(y, x);
    if (angle < 0.0) angle += kFullTurn;
    const int sector = static_cast<int>(angle / kFullTurn * kSectors) % kSectors;
    const int bin = ring * kSectors + sector;
    query[bin] = std::max(query[bin], point.z + 1.0f);
    occupied[sector] = true;
  }
  const float query_norm = query.norm();
  diagnostics.query_bins = static_cast<int>((query.array() != 0.0f).count());
  diagnostics.query_sectors = static_cast<int>(std::count(occupied.begin(), occupied.end(), true));
  if (!std::isfinite(query_norm) || query_norm < 1.0f || diagnostics.query_bins < 30) return {};

  using Rows = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  Rows shifted(kSectors, width);
  for (int shift = 0; shift < kSectors; ++shift) {
    for (int ring = 0; ring < rings; ++ring) {
      const float *row = query.data() + ring * kSectors;
      const float *split = row + kSectors - shift;
      float *out = shifted.data() + shift * width + ring * kSectors;
      out = std::copy(split, row + kSectors, out);
      std::copy(row, split, out);
    }
  }

  struct ScoredPlace {
    ContextCandidate candidate;
    float score;
  };
  std::vector<ScoredPlace> places;
  const std::size_t count = bank.size() / kRowWidth;
  places.reserve(count);
  constexpr float full_min = 0.45f, observed_min = 0.65f, alternate_margin = 0.05f;
  const int minimum_shared_bins = std::max(16, (diagnostics.query_bins + 1) / 2);
  for (std::size_t index = 0; index < count; ++index) {
    const float *place = bank.data() + index * kRowWidth;
    const Eigen::Map<const Eigen::VectorXf> descriptor(place + 2, width);
    const float denominator = query_norm * descriptor.norm();
    if (!std::isfinite(denominator) || denominator < 1.0f) continue;
    std::array<float, kSectors> full_scores{};
    for (int shift = 0; shift < kSectors; ++shift) {
      const Eigen::Map<const Eigen::VectorXf> rotated(shifted.data() + shift * width, width);
      full_scores[shift] = rotated.dot(descriptor) / denominator;
    }
    const auto best_full = std::max_element(full_scores.begin(), full_scores.end());
    auto scores = full_scores;
    const bool use_observed = *best_full < full_min;
    const float threshold = use_observed ? observed_min : full_min;
    if (use_observed) {
      if (diagnostics.query_sectors < 10 || *best_full < 0.20f) continue;
      std::array<float, kSectors> sector_energy{};
      for (int ring = 0; ring < rings; ++ring) {
        for (int sector = 0; sector < kSectors; ++sector) {
          const float v = descriptor[ring * kSectors + sector];
          sector_energy[sector] += v * v;
        }
      }
      scores.fill(0.f);
      for (int shift = 0; shift < kSectors; ++shift) {
        if (full_scores[shift] < 0.20f) continue;
        float observed_energy = 0.f;
        int shared_bins = 0;
        const float *rotated = shifted.data() + shift * width;
        for (int sector = 0; sector < kSectors; ++sector) {
          if (!occupied[(sector + kSectors - shift) % kSectors]) continue;
          observed_energy += sector_energy[sector];
          for (int bin = sector; bin < width; bin += kSectors)
            if (rotated[bin] != 0.f && descriptor[bin] != 0.f) ++shared_bins;
        }
        if (observed_energy >= 1.f && shared_bins >= minimum_shared_bins)
          scores[shift] = full_scores[shift] * denominator / (query_norm * std::sqrt(observed_energy));
      }
    }
    const auto best = std::max_element(scores.begin(), scores.end());
    if (!(*best >= threshold)) continue;
    const int best_shift = static_cast<int>(best - scores.begin());
    int alternate = -1;
    for (int shift = 0; shift < kSectors; ++shift) {
      const int difference = std::abs(best_shift - shift);
      if (std::min(difference, kSectors - difference) < 4 ||
          scores[shift] < std::max(threshold, *best - alternate_margin)) continue;
      if (alternate < 0 || scores[shift] > scores[alternate]) alternate = shift;
    }
    ContextCandidate candidate{place[0], place[1], best_shift * kFullTurn / kSectors, index,
                               full_scores[best_shift], std::nullopt, std::nullopt};
    if (use_observed) candidate.observed_score = *best;
    if (alternate >= 0) candidate.alternate_yaw = alternate * kFullTurn / kSectors;
    // Full-descriptor matches keep priority. Masked comparisons can recover places
    // absent from the full ranking, but can't bypass geometric verification.
    places.push_back({candidate, candidate.full_score});
  }

  std::sort(places.begin(), places.end(), [](const ScoredPlace &a, const ScoredPlace &b) {
    if (a.score == b.score) return a.candidate.index < b.candidate.index;
    return a.score > b.score;
  });
  std::vector<ContextCandidate> matches;
  for (auto place = places.begin(); place != places.end() && matches.size() < 5; ++place) {
    const auto &candidate = place->candidate;
    const bool nearby = std::any_of(matches.begin(), matches.end(), [&](const ContextCandidate &match) {
      return std::hypot(match.x - candidate.x, match.y - candidate.y) < 2.0;
    });
    if (!nearby) matches.push_back(candidate);
  }
  return matches;
}

}  // namespace qdog_lidar_bridge
