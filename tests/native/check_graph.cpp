// Compare each allowed cell and its incident edges with the frozen planner.
#include <fast3d_planner/multilevel.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>

namespace {
struct Cell { int x, y, z; };
using Key = std::array<int, 3>;
using Cells = std::set<Key>;
Key key(Cell c) { return {c.x, c.y, c.z}; }

void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

void snapTest() {
  const Cells allowed{{2, 2, 2}, {3, 0, 0}};
  auto legal = [&](Cell c) { return allowed.count(key(c)); };
  Cell out{};
  require(!fast3d::multilevel::snap(Cell{}, 1, legal, out), "outside radius");
  require(fast3d::multilevel::snap(Cell{}, 2, legal, out) &&
          key(out) == Key{2, 2, 2}, "cube corner");
  require(fast3d::multilevel::snap(Cell{}, 3, legal, out) &&
          key(out) == Key{3, 0, 0}, "nearest point is on a later shell");
}

void compare() {
  std::string scene;
  int supportCount, count, total = 0;
  while (std::cin >> scene >> supportCount >> count) {
    Cells support, allowed;
    auto readCells = [](Cells& cells, int n) {
      for (int i = 0; i < n; ++i) {
        Cell c{};
        std::cin >> c.x >> c.y >> c.z;
        cells.insert(key(c));
      }
      require(static_cast<int>(cells.size()) == n, "cell count");
    };
    readCells(support, supportCount);
    readCells(allowed, count);
    auto hasFloor = [&](Cell c) { return support.count(key(c)); };
    auto legal = [&](Cell c) { return allowed.count(key(c)); };
    for (const auto& a : allowed) {
      Cell p{a[0], a[1], a[2]};
      double edge, penalty;
      unsigned mask;
      require(bool(std::cin >> edge >> penalty >> mask), "missing graph data");
      const double d = fast3d::multilevel::margin(p, .20, hasFloor);
      require(std::abs(d - edge) < 1.e-10, "edge margin");
      const double clipped = fast3d::multilevel::margin(p, .20, hasFloor, .56);
      require(std::abs(fast3d::multilevel::penalty(clipped, .56) - penalty) < 1.e-10,
              "edge penalty");
      unsigned bit = 1, actual = 0;
      for (int i = -1; i <= 1; ++i)
        for (int j = -1; j <= 1; ++j)
          for (int k = -1; k <= 1; ++k) {
            if (i == 0 && j == 0 && k == 0) continue;
            const Cell q{p.x + i, p.y + j, p.z + k};
            if (legal(q) && fast3d::multilevel::admissible(p, q, legal)) actual |= bit;
            bit <<= 1;
          }
      require(actual == mask, "neighbor mask");
    }
    std::cout << scene << " " << count << " cells verified\n";
    ++total;
  }
  require(total == 6, "expected six fixtures");
}
}  // namespace

int main(int argc, char**) {
  try {
    snapTest();
    if (argc > 1) compare();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Graph check failed: " << e.what() << '\n';
    return 1;
  }
}
