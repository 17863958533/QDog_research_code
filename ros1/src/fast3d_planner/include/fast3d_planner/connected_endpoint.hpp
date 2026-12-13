#pragma once
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_set>
#include <vector>

namespace fast3d {
enum class EndpointKind { Connected, Fallback, Disconnected, Budget };
template<class Cell> struct EndpointResult {
  EndpointKind kind;
  Cell endpoint;
  std::size_t discovered;
};

// Traverse exactly the existing graph. Scoring only selects an endpoint; it
// never inserts cells, changes edges, or turns an unobserved gap into free space.
template<class Cell, class Hash, class Edge, class Score, class Stop>
EndpointResult<Cell> connectedEndpoint(
    const Cell &start, const Cell &goal,
    const std::unordered_set<Cell,Hash> &cells, const std::vector<Cell> &directions,
    Edge edge, Score score, Stop stop, std::size_t max_discovered,
    bool preserve_connected_goal=true) {
  std::unordered_set<Cell,Hash> visited{start};
  std::vector<Cell> pending{start};
  Cell best=goal;
  double best_score=std::numeric_limits<double>::infinity();
  for(std::size_t cursor=0;cursor<pending.size();++cursor) {
    if((cursor & 255u)==0 && stop()) return {EndpointKind::Budget,goal,visited.size()};
    const Cell current=pending[cursor];
    if(preserve_connected_goal && current==goal) return {EndpointKind::Connected,goal,visited.size()};
    const double candidate_score=score(current);
    const bool lexicographic=current.x<best.x || (current.x==best.x &&
      (current.y<best.y || (current.y==best.y && current.z<best.z)));
    if(std::isfinite(candidate_score) && (candidate_score<best_score ||
        (candidate_score==best_score && lexicographic))) {
      best=current;best_score=candidate_score;
    }
    for(const Cell &d:directions) {
      const Cell next{current.x+d.x,current.y+d.y,current.z+d.z};
      if(visited.count(next) || !cells.count(next) || !edge(current,next)) continue;
      visited.insert(next);
      if(visited.size()>max_discovered) return {EndpointKind::Budget,goal,visited.size()};
      pending.push_back(next);
    }
  }
  return {std::isfinite(best_score)?EndpointKind::Fallback:EndpointKind::Disconnected,best,visited.size()};
}
}  // namespace fast3d
