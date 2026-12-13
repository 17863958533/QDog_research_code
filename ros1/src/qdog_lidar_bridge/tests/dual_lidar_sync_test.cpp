#include "qdog_lidar_bridge/dual_lidar_sync.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

using qdog_lidar_bridge::SyncStep;
using qdog_lidar_bridge::causalScanWindow;
using qdog_lidar_bridge::decidePair;
using qdog_lidar_bridge::syncReady;

static void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

static uint64_t ns(double seconds) {
  return static_cast<uint64_t>(seconds * 1e9);
}

int main() {
  try {
    const double window = 0.010;
    require(syncReady(3.0, 3.0) && !syncReady(2.999, 3.0), "warmup opens at three seconds");

    auto near = decidePair(ns(10.000), ns(10.002), window);
    require(near.step == SyncStep::Fuse && near.drop_index < 0, "2 ms pair is fused");

    auto edge = decidePair(10000000000ULL, 10010000000ULL, window);
    require(edge.step == SyncStep::Fuse, "10 ms pair is fused");

    auto late_upper = decidePair(10000000000ULL, 10010000001ULL, window);
    require(late_upper.step == SyncStep::DropOlder && late_upper.drop_index == 0,
            "upper scan just beyond 10 ms is dropped, not published alone");

    auto late_lower = decidePair(ns(10.200), ns(10.000), window);
    require(late_lower.step == SyncStep::DropOlder && late_lower.drop_index == 1,
            "lower scan 200 ms earlier is dropped, not published alone");

    // After warmup, in-sync 10 Hz scans all fuse. An unmatched upper scan is dropped
    // and the following mate still fuses. No single-lidar frame is emitted.
    std::vector<uint64_t> upper, lower;
    for (int i = 0; i < 10; ++i) {
      upper.push_back(ns(4.0 + 0.1 * i));
      lower.push_back(ns(4.002 + 0.1 * i));
    }
    upper.push_back(ns(5.00));
    upper.push_back(ns(5.10));
    lower.push_back(ns(5.102));

    int fused = 0, dropped = 0;
    std::size_t iu = 0, il = 0;
    while (iu < upper.size() && il < lower.size()) {
      const auto decision = decidePair(upper[iu], lower[il], window);
      if (decision.step == SyncStep::Fuse) {
        ++fused;
        ++iu;
        ++il;
      } else if (decision.drop_index == 0) {
        ++dropped;
        ++iu;
      } else {
        ++dropped;
        ++il;
      }
    }
    require(fused == 11 && dropped == 1, "only the unmatched upper scan is dropped");
    const uint64_t start = 10000000000ULL;
    const auto first = causalScanWindow(start, 0, 100000000ULL);
    require(first.begin == start && first.end == start + 100000000ULL,
            "first frame uses the upper scan start and nominal period");
    require(!first.contains(first.begin - 1) && first.contains(first.begin) &&
            first.contains(first.end - 1) && !first.contains(first.end),
            "point inclusion uses a half-open interval");
    const auto next = causalScanWindow(first.end - 2000000ULL, first.end - 1, 100000000ULL);
    require(next.begin == first.end && next.end == first.end + 98000000ULL,
            "early upper scan starts after the previous retained tail");
    require(!next.contains(first.end - 1), "previous frame tail cannot be retained again");
    std::cout << "dual_lidar_sync_test ok\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
