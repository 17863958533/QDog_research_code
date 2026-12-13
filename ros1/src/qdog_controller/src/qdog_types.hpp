#pragma once

#include <cstdint>
#include <string>

namespace qdog
{

struct Vec3
{
  double x{0};
  double y{0};
  double z{0};
};

struct Quat
{
  double w{1};
  double x{0};
  double y{0};
  double z{0};
};

struct TwistCmd
{
  double vx{0};
  double wz{0};
};

struct OdomSample
{
  Vec3 position;
  Quat orientation;
  double stamp{0};
  double received{0};
  bool valid{false};
};

struct CommandSample
{
  Vec3 position;
  Vec3 velocity;
  Vec3 acceleration;
  double yaw{0};
  std::uint32_t trajectory_id{0};
  int trajectory_flag{0};
  double stamp{0};
  double received{0};
  std::string topic;
  bool valid{false};
};

struct TrajectoryGeometrySample
{
  std::int32_t trajectory_id{0};
  double tangent_yaw{0};
  double curvature{0};
  double stamp{0};
  double received{0};
  bool geometry_valid{false};
  bool complete{false};
  // Polynomial speed before the player's time scaling, including at a hold.
  double nominal_speed{0};
};

struct CloudSample
{
  double stamp{0};
  double received{0};
  bool valid{false};
};

}  // namespace qdog
