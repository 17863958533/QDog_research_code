#pragma once
#include <sensor_msgs/PointCloud2.h>
#include <cstdint>
namespace geonav3d {
inline bool validXYZ(const sensor_msgs::PointCloud2& msg) {
  if(msg.header.frame_id.empty() || !msg.width || !msg.height || msg.is_bigendian ||
     msg.point_step<12 || msg.row_step!=std::uint64_t(msg.width)*msg.point_step ||
     msg.data.size()!=std::uint64_t(msg.row_step)*msg.height) return false;
  for(const char* name:{"x","y","z"}) {
    bool found=false;
    for(const auto& f:msg.fields) if(f.name==name && f.datatype==sensor_msgs::PointField::FLOAT32 &&
        f.count==1 && std::uint64_t(f.offset)+4<=msg.point_step)found=true;
    if(!found)return false;
  }
  return true;
}
}
