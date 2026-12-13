#pragma once

#include <algorithm>
#include <cstdint>
#include <cmath>

namespace qdog_lidar_bridge {

enum class SyncStep { Fuse, DropOlder };

struct SyncDecision {
  SyncStep step;
  int drop_index;
};

inline double timebaseDeltaSec(uint64_t upper, uint64_t lower) {
  return static_cast<double>(static_cast<int64_t>(upper) - static_cast<int64_t>(lower)) * 1e-9;
}

// Both scans are already in hand. Within the window they are one fused frame.
// Beyond it, the older scan is discarded and nothing is published.
inline SyncDecision decidePair(uint64_t upper, uint64_t lower, double window_s) {
  const auto delta_ns = static_cast<int64_t>(upper) - static_cast<int64_t>(lower);
  const auto window_ns = static_cast<int64_t>(std::llround(window_s * 1e9));
  const auto abs_ns = delta_ns < 0 ? -delta_ns : delta_ns;
  if (abs_ns <= window_ns) return {SyncStep::Fuse, -1};
  return {SyncStep::DropOlder, delta_ns < 0 ? 0 : 1};
}

struct ScanWindow {
  uint64_t begin;
  uint64_t end;

  bool contains(uint64_t stamp) const { return stamp >= begin && stamp < end; }
};

// Bound the nominal upper scan window by the previous retained sample.
inline ScanWindow causalScanWindow(uint64_t upper_start, uint64_t previous_tail,
                                   uint64_t nominal_span) {
  return {std::max(upper_start, previous_tail + 1), upper_start + nominal_span};
}

inline bool syncReady(double elapsed_s, double warmup_s) {
  return elapsed_s >= warmup_s;
}

}  // namespace qdog_lidar_bridge
