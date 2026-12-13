#pragma once
namespace fast3d {
// Standing cells are generated as occupied support index + 1. Path consumers
// must agree whether a published Z denotes that free center or its support.
inline double publishedRouteHeight(double standing_z,double resolution,bool support_surface) {
  return standing_z-(support_surface?resolution:0.0);
}
inline double standingStartFromBody(double body_z,double body_to_standing_offset) {
  return body_z-body_to_standing_offset;
}
// Hit-only OctoMaps end at the upper face of their highest occupied voxel.
// The measured support still has a standing voxel immediately above it.
inline double standingUpperBound(double occupied_upper_z, double resolution) {
  return occupied_upper_z + resolution;
}
} // namespace fast3d
