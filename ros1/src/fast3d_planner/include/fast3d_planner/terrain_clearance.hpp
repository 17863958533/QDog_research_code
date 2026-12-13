#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fast3d {
// Observed-column clearance around a supported surface. The local ground plane
// is fitted from measured low returns; neither world geometry nor truth enters.
template<class Cell,class Hash> class TerrainClearance {
 public:
  struct BlockingColumn {
    int x,y;double ground,lower,upper,hit_z;std::vector<int> z_indices;
  };
  struct Detail {
    bool clear=true,fitted=false;
    double origin_x=0,origin_y=0,model_z=0,model_a=0,model_b=0;
    double fit_z=0,fit_a=0,fit_b=0,max_residual=0;
    const char *fit_reason="sparse";
    std::vector<BlockingColumn> blockers;
  };
 private:
  struct Offset {int x,y;double distance;};
  struct Plane {
    double x,y,z,a=0,b=0;bool fitted=false;
    double fit_z=0,fit_a=0,fit_b=0,residual=0;const char *reason="sparse";
  };
  double resolution_,radius_,height_,step_,slope_,min_height_;
  std::unordered_map<std::uint64_t,std::vector<int>> columns_;
  std::unordered_map<Cell,Plane,Hash> planes_;
  std::vector<Offset> fit_offsets_,body_offsets_;
  std::size_t fitted_=0;
  std::size_t residual_rejected_=0;
  static std::uint64_t xy(int x,int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x))<<32)|static_cast<std::uint32_t>(y);
  }
  static int tile(int value) {return value>=0 ? value/4 : -((-value+3)/4);}
  std::vector<Offset> offsets(double radius) const {
    std::vector<Offset> out;
    const int n=static_cast<int>(std::ceil(radius/resolution_));
    for(int x=-n;x<=n;++x) for(int y=-n;y<=n;++y) {
      const double d=resolution_*std::hypot(x,y);
      if(d<=radius+1e-9) out.push_back({x,y,d});
    }
    return out;
  }
  bool nearestHeight(const std::vector<int> &values,double hint,double &height) const {
    const double wanted=hint/resolution_-.5;
    auto above=std::lower_bound(values.begin(),values.end(),wanted);
    if(above==values.end()) height=(values.back()+.5)*resolution_;
    else {
      height=(*above+.5)*resolution_;
      if(above!=values.begin()) {
        const double previous=(*(above-1)+.5)*resolution_;
        if(std::abs(previous-hint)<std::abs(height-hint)) height=previous;
      }
    }
    return true;
  }
  const Plane &plane(Cell cell) {
    const Cell key{tile(cell.x),tile(cell.y),cell.z};
    auto cached=planes_.find(key);if(cached!=planes_.end()) return cached->second;
    const int center_x=key.x*4+2,center_y=key.y*4+2;
    Plane result{(center_x+.5)*resolution_,(center_y+.5)*resolution_,(cell.z-.5)*resolution_};
    result.fit_z=result.z;
    struct Sample {double x,y,z;};
    std::vector<Sample> samples;samples.reserve(fit_offsets_.size());
    double sx=0,sy=0,sz=0,xx=0,yy=0,xy_sum=0,xz=0,yz=0;int count=0;
    for(const Offset &offset:fit_offsets_) {
      auto column=columns_.find(xy(center_x+offset.x,center_y+offset.y));
      if(column==columns_.end()) continue;
      double z;nearestHeight(column->second,result.z,z);
      // Reject roofs/tall surfaces while retaining voxel-quantized slope and
      // step observations around this candidate's actual supporting elevation.
      if(std::abs(z-result.z)>step_+slope_*offset.distance+.5*resolution_) continue;
      const double x=offset.x*resolution_,y=offset.y*resolution_;
      samples.push_back({x,y,z});
      ++count;sx+=x;sy+=y;sz+=z;xx+=x*x;yy+=y*y;xy_sum+=x*y;xz+=x*z;yz+=y*z;
    }
    if(count>=6) {
      result.reason="degenerate";
      const double vx=xx-sx*sx/count,vy=yy-sy*sy/count,cov=xy_sum-sx*sy/count;
      const double det=vx*vy-cov*cov;
      const double minor=(vx+vy-std::hypot(vx-vy,2*cov))/(2*count);
      if(det>1e-9 && minor>.0025) {
        const double zx=xz-sx*sz/count,zy=yz-sy*sz/count;
        const double a=(zx*vy-zy*cov)/det,b=(zy*vx-zx*cov)/det;
        const double z=(sz-a*sx-b*sy)/count;
        double max_residual=0;
        for(const auto &sample:samples)
          max_residual=std::max(max_residual,std::abs(sample.z-z-a*sample.x-b*sample.y));
        result.fit_z=z;result.fit_a=a;result.fit_b=b;result.residual=max_residual;
        // A stair is a stepped surface. Residual up to one riser still describes
        // that supporting plane; a roof or post is excluded before the fit.
        const double residual_limit=std::max(.5*resolution_,step_);
        result.reason=max_residual>residual_limit+1e-9 ? "residual" :
          std::hypot(a,b)>slope_ ? "slope" : std::abs(z-result.z)>step_+.5*resolution_ ? "height" : "fitted";
        if(max_residual>residual_limit+1e-9)++residual_rejected_;
        if(max_residual<=residual_limit+1e-9 && std::hypot(a,b)<=slope_ &&
           std::abs(z-result.z)<=step_+.5*resolution_) {
          result.a=a;result.b=b;result.z=z;result.fitted=true;++fitted_;
        }
      }
    }
    return planes_.emplace(key,result).first->second;
  }
 public:
  TerrainClearance(const std::unordered_set<Cell,Hash> &occupied,double resolution,
                   double body_radius,double body_height,double max_step,double max_slope,
                   double body_min_height=0)
    :resolution_(resolution),radius_(body_radius),height_(body_height),step_(max_step),slope_(max_slope),
     min_height_(body_min_height) {
    for(const Cell &cell:occupied) columns_[xy(cell.x,cell.y)].push_back(cell.z);
    for(auto &column:columns_) {
      auto &values=column.second;std::sort(values.begin(),values.end());
      values.erase(std::unique(values.begin(),values.end()),values.end());
    }
    fit_offsets_=offsets(.50);
    // One half diagonal for occupied voxel extent, one for the swept path
    // between neighboring XY nodes. The configured radius includes its margin.
    body_offsets_=offsets(radius_+std::sqrt(2.0)*resolution_);
  }
  bool clear(Cell cell,Detail *detail=nullptr) {
    const Plane model=plane(cell);
    if(detail) {
      *detail=Detail{};detail->fitted=model.fitted;detail->origin_x=model.x;detail->origin_y=model.y;
      detail->model_z=model.z;detail->model_a=model.a;detail->model_b=model.b;
      detail->fit_z=model.fit_z;detail->fit_a=model.fit_a;detail->fit_b=model.fit_b;
      detail->max_residual=model.residual;detail->fit_reason=model.reason;
    }
    const double center_x=(cell.x+.5)*resolution_,center_y=(cell.y+.5)*resolution_;
    for(const Offset &offset:body_offsets_) {
      auto column=columns_.find(xy(cell.x+offset.x,cell.y+offset.y));
      if(column==columns_.end()) continue; // unknown never becomes fabricated free data
      const double dx=center_x+offset.x*resolution_-model.x,dy=center_y+offset.y*resolution_-model.y;
      const double ground=model.z+model.a*dx+model.b*dy;
      // A rise the dog can walk, step plus slope over this distance, is the
      // next tread. Only geometry above that band is a wall.
      const double climb=step_+slope_*offset.distance+.5*resolution_;
      const double lower=ground+std::max(climb,min_height_),upper=ground+height_;
      const auto &values=column->second;
      if((values.back()+.5)*resolution_<=lower) continue;
      auto first=std::upper_bound(values.begin(),values.end(),lower/resolution_-.5);
      if(first!=values.end() && (*first+.5)*resolution_<=upper) {
        if(!detail)return false;
        detail->clear=false;
        if(detail->blockers.size()<8) {
          std::vector<int> zs(values.begin(),values.begin()+std::min<std::size_t>(64,values.size()));
          detail->blockers.push_back({cell.x+offset.x,cell.y+offset.y,ground,lower,upper,
                                     (*first+.5)*resolution_,std::move(zs)});
        }
      }
    }
    return detail ? detail->clear : true;
  }
  std::size_t cachedPlanes() const {return planes_.size();}
  std::size_t fittedPlanes() const {return fitted_;}
  std::size_t residualRejectedPlanes() const {return residual_rejected_;}
};
} // namespace fast3d
