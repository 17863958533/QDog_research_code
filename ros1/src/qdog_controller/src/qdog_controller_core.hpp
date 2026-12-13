#pragma once

#include <string>

#include "qdog_types.hpp"
#include "velocity_shaper.hpp"

namespace qdog
{

struct ControllerParams
{
  double pos_gain{1.2};
  double vel_gain{1.0};
  double yaw_gain{1.5};
  double max_vx{0.6};
  double max_wz{0.6};
  double linear_accel{0.5};
  double linear_decel{0.6};
  double angular_accel{1.0};
  double linear_jerk{2.5};
  double angular_jerk{5.0};
  double nominal_period{1.0 / 50.0};
  double geometry_speed_low{0.05};
  double geometry_speed_high{0.15};
  double catch_up_speed{0.18};
  double heading_lookahead{0.35};
  double command_timeout{0.3};
  double odom_timeout{0.5};
  double cloud_timeout{0.5};
  double future_stamp_tolerance{0.05};
  double turn_in_place_angle{0.7};
  double goal_xy{0.2};
  double heading_speed{0.03};
};

struct MotionDiagnostics
{
  double trajectory_id{0};
  double reference_speed{0};
  double nominal_speed{0};
  double geometry_weight{0};
  double curvature{0};
  double heading_error{0};
  double along_error{0};
  double cross_error{0};
  double tracking_cap{0};
  double target_vx{0};
  double target_wz{0};
  double output_vx{0};
  double output_wz{0};
  double linear_accel{0};
  double angular_accel{0};
  double endpoint{0};
};

struct ControlOutput
{
  TwistCmd twist;
  std::int32_t tracking_trajectory_id{0};
  double tracking_speed_limit{0};
  std::string status;
  MotionDiagnostics diagnostics;
};

class QdogControllerCore
{
public:
  explicit QdogControllerCore(ControllerParams params = {});

  void setParams(const ControllerParams & params);
  void setOdom(const OdomSample & odom);
  void setCommand(const CommandSample & command);
  void setTrajectoryGeometry(const TrajectoryGeometrySample & geometry);
  void setCloudStamp(double stamp, double received);
  void setGoal(const Vec3 & position);
  void clearGoal() { goal_valid_ = false; }
  void setSpeedLimit(double limit);
  void cancel();

  ControlOutput tick(double now);

private:
  bool fresh(double now, double received, double stamp, double timeout) const;
  void resetTracking();
  double headingScale(double abs_error) const;
  double blendHeading(double preview, double tangent, double weight);
  double terminalSpeed(double target, double remaining, double dt,
                       const MotionLimits & limits) const;

  ControllerParams params_;
  OdomSample odom_;
  CommandSample command_;
  TrajectoryGeometrySample geometry_;
  CloudSample cloud_;
  Vec3 goal_;
  bool goal_valid_{false};
  double speed_limit_;
  bool have_speed_limit_{false};
  bool blending_heading_{false};
  double heading_offset_{0};
  VelocityShaper linear_shaper_;
  VelocityShaper angular_shaper_;
  double last_tick_{-1};
};

}  // namespace qdog
