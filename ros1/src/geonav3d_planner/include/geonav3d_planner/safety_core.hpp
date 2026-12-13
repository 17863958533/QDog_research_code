#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <queue>
#include <vector>

namespace geonav3d {
struct Point2 { double x, y; };
struct Velocity { double x, y, yaw; };

inline bool fresh(double now, double stamp, double timeout) {
  return std::isfinite(now) && std::isfinite(stamp) && stamp > 0 &&
         now - stamp >= -0.05 && now - stamp <= timeout;
}
inline std::size_t sampleStride(std::size_t count, std::size_t budget) {
  return std::max<std::size_t>(1, (count + std::max<std::size_t>(1,budget) - 1) /
                                  std::max<std::size_t>(1,budget));
}

// Swept rectangular body until a complete stop. Include sensor/command latency,
// diagonal translation and yaw; do not allow smoothing to bypass this check.
inline bool brakingCollision(const std::vector<Point2>& points, Velocity v,
    double half_length, double half_width, double margin,
    double latency, double brake, double yaw_brake) {
  if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.yaw)) return true;
  brake=std::max(0.05,brake); yaw_brake=std::max(0.05,yaw_brake);
  const double speed=std::hypot(v.x,v.y);
  const double stop=std::max(speed/brake,std::abs(v.yaw)/yaw_brake);
  const double end=latency+stop;
  const double radius=std::hypot(half_length+margin,half_width+margin);
  const double dt=std::min(0.05,0.025/std::max(0.05,speed+std::abs(v.yaw)*radius));
  double x=0,y=0,yaw=0;
  for (double t=0;t<=end+dt;t+=dt) {
    const double c=std::cos(yaw),s=std::sin(yaw);
    for (const auto& p:points) {
      const double dx=p.x-x,dy=p.y-y;
      if (std::abs(c*dx+s*dy)<=half_length+margin+0.025 &&
          std::abs(-s*dx+c*dy)<=half_width+margin+0.025) return true;
    }
    const double elapsed=std::max(0.0,t-latency);
    const double linear_scale=speed>0 ? std::max(0.0,1-elapsed*brake/speed):0;
    const double angular_scale=std::abs(v.yaw)>0 ? std::max(0.0,1-elapsed*yaw_brake/std::abs(v.yaw)):0;
    x+=dt*linear_scale*(c*v.x-s*v.y);
    y+=dt*linear_scale*(s*v.x+c*v.y);
    yaw+=dt*angular_scale*v.yaw;
  }
  return false;
}

// Bounded 8-connected search. No diagonal corner cutting; cancellation is also
// checked during expansion. The caller owns the fixed-size rolling grid.
template<class Allowed, class Expired>
std::vector<int> gridDetour(int width,int start,int goal,int max_expansions,
                            Allowed allowed,Expired expired,int& expanded) {
  expanded=0;
  if(width<1 || width>512 || start<0 || goal<0 || start>=width*width || goal>=width*width ||
     !allowed(start) || !allowed(goal)) return {};
  struct Entry { double f; int i; bool operator<(const Entry& b) const {return f>b.f;} };
  std::priority_queue<Entry> open;
  std::vector<double> cost(width*width,std::numeric_limits<double>::infinity());
  std::vector<int> parent(width*width,-1);
  std::vector<bool> closed(width*width,false);
  auto heuristic=[&](int i){return std::hypot(i%width-goal%width,i/width-goal/width);};
  cost[start]=0;open.push({heuristic(start),start});
  while(!open.empty() && expanded<max_expansions && !expired()) {
    int i=open.top().i;open.pop();if(closed[i])continue;closed[i]=true;++expanded;
    if(i==goal) {
      std::vector<int> path;
      for(int p=goal;p!=-1;p=parent[p])path.push_back(p);
      std::reverse(path.begin(),path.end());return path;
    }
    const int x=i%width,y=i/width;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
      if(!dx&&!dy)continue;
      int nx=x+dx,ny=y+dy;if(nx<0||ny<0||nx>=width||ny>=width)continue;
      int n=ny*width+nx;if(closed[n]||!allowed(n))continue;
      if(dx&&dy&&(!allowed(y*width+nx)||!allowed(ny*width+x)))continue;
      double c=cost[i]+(dx&&dy?std::sqrt(2.0):1.0);
      if(c>=cost[n])continue;
      cost[n]=c;parent[n]=i;open.push({c+heuristic(n),n});
    }
  }
  return {};
}
} // namespace geonav3d
