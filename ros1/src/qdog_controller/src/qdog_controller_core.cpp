#include "qdog_controller_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace qdog
{
namespace
{
double wrap(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double yawOf(const Quat & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double smoothstep(double t)
{
  t = std::clamp(t, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

}  // namespace

QdogControllerCore::QdogControllerCore(ControllerParams params)
: params_(params), speed_limit_(params.max_vx)
{
}

void QdogControllerCore::setParams(const ControllerParams & params)
{
  params_ = params;
  // Keep the current trajectory, output ramp and heading through live tuning.
  // Before the first planner limit, the default cap follows the selected speed.
  if (!have_speed_limit_)
    speed_limit_ = params.max_vx;
}

void QdogControllerCore::setOdom(const OdomSample & odom) { odom_ = odom; }
void QdogControllerCore::setCommand(const CommandSample & command) { command_ = command; }
void QdogControllerCore::setTrajectoryGeometry(const TrajectoryGeometrySample & geometry)
{
  geometry_ = geometry;
}

void QdogControllerCore::setCloudStamp(double stamp, double received)
{
  cloud_ = {stamp, received, true};
}

void QdogControllerCore::setGoal(const Vec3 & position)
{
  goal_ = position;
  goal_valid_ = true;
}

void QdogControllerCore::setSpeedLimit(double limit)
{
  if (std::isfinite(limit) && limit >= 0.0)
  {
    speed_limit_ = limit;
    have_speed_limit_ = true;
  }
}

void QdogControllerCore::cancel()
{
  command_ = {};
  geometry_ = {};
  goal_valid_ = false;
  resetTracking();
}

void QdogControllerCore::resetTracking()
{
  blending_heading_ = false;
  heading_offset_ = 0.0;
  linear_shaper_.reset();
  angular_shaper_.reset();
  last_tick_ = -1.0;
}

double QdogControllerCore::headingScale(double abs_error) const
{
  // One curve for both entering and leaving a turn; no recovery-state jump.
  const double stop = std::max(1e-3, params_.turn_in_place_angle);
  const double full = 0.5 * stop;
  return 1.0 - smoothstep((abs_error - full) / (stop - full));
}

double QdogControllerCore::blendHeading(double preview, double tangent, double weight)
{
  double offset = wrap(tangent - preview);
  if (blending_heading_)
    offset = heading_offset_ + wrap(offset - heading_offset_);
  heading_offset_ = offset;
  // Keep the interpolation branch through an antipodal crossing. At either
  // endpoint, equivalent 2*pi branches produce the same physical heading.
  blending_heading_ = weight > 0.0 && weight < 1.0;
  return preview + weight * offset;
}

double QdogControllerCore::terminalSpeed(double target, double remaining, double dt,
                                        const MotionLimits & limits) const
{
  // Predict this tick and the same shaper's complete stopping trajectory.
  // This replaces the constant-deceleration sqrt(2*a*d) envelope.
  const auto distance = [&](double next_target) {
    auto predicted = linear_shaper_;
    predicted.advance(next_target, dt, limits);
    return predicted.lastDisplacement() + predicted.stoppingDistance(limits);
  };
  if (distance(target) <= remaining)
    return target;
  if (distance(0.0) >= remaining)
    return 0.0;
  double low = 0.0;
  double high = target;
  for (int i = 0; i < 20; ++i) {
    const double mid = 0.5 * (low + high);
    if (distance(mid) <= remaining) low = mid;
    else high = mid;
  }
  return low;
}

bool QdogControllerCore::fresh(double now, double received, double stamp, double timeout) const
{
  if (stamp <= 0.0) return false;
  const double received_age = now - received;
  const double sample_age = now - stamp;
  return received_age >= 0.0 && received_age <= timeout &&
         sample_age >= -params_.future_stamp_tolerance && sample_age <= timeout;
}

ControlOutput QdogControllerCore::tick(double now)
{
  ControlOutput out;
  if (!odom_.valid || !command_.valid) {
    resetTracking();
    return out;
  }
  if (!fresh(now, command_.received, command_.stamp, params_.command_timeout) ||
      command_.trajectory_flag != 1) {
    resetTracking();
    out.status = "hold: command stale or stopped";
    return out;
  }
  if (!fresh(now, odom_.received, odom_.stamp, params_.odom_timeout) ||
      !cloud_.valid ||
      !fresh(now, cloud_.received, cloud_.stamp, params_.cloud_timeout)) {
    resetTracking();
    out.status = "hold: odometry or cloud stale";
    return out;
  }

  const double dx = command_.position.x - odom_.position.x;
  const double dy = command_.position.y - odom_.position.y;
  const double reference = std::hypot(command_.velocity.x, command_.velocity.y);
  const double goal_distance = std::hypot(goal_.x - odom_.position.x, goal_.y - odom_.position.y);
  const bool matching_progress = geometry_.trajectory_id > 0 &&
    command_.trajectory_id == static_cast<std::uint32_t>(geometry_.trajectory_id) &&
    fresh(now, geometry_.received, geometry_.stamp, params_.command_timeout);
  const bool matching_geometry = matching_progress && !geometry_.complete && geometry_.geometry_valid &&
    std::isfinite(geometry_.tangent_yaw) && std::isfinite(geometry_.curvature);
  // Stop inside the planner's 0.15 m measured arrival radius.
  const double capture_distance = std::min(params_.goal_xy, 0.10);
  const bool endpoint = goal_valid_ && (matching_progress ? geometry_.complete : reference < 0.01) &&
    std::hypot(command_.position.x - goal_.x, command_.position.y - goal_.y) <= params_.goal_xy;
  const bool at_goal = endpoint && goal_distance <= capture_distance;

  const double dt = last_tick_ < 0.0 ? params_.nominal_period :
    std::clamp(now - last_tick_, 0.0, 0.1);
  last_tick_ = now;
  const MotionLimits linear_limits{params_.linear_accel, params_.linear_decel, params_.linear_jerk};
  const MotionLimits angular_limits{params_.angular_accel, params_.angular_accel, params_.angular_jerk};
  auto & diagnostic = out.diagnostics;
  diagnostic.trajectory_id = command_.trajectory_id;
  diagnostic.reference_speed = reference;
  diagnostic.nominal_speed = matching_geometry ? geometry_.nominal_speed : reference;
  diagnostic.endpoint = endpoint ? 1.0 : 0.0;

  TwistCmd target;
  double curvature = 0.0;
  double steering = 0.0;
  if (!at_goal) {
    double heading = command_.yaw;
    if (endpoint) {
      // A finished trajectory can still be ahead of the measured body.
      heading = std::atan2(dy, dx);
      blending_heading_ = false;
    } else if (matching_geometry) {
      const double weight = smoothstep((geometry_.nominal_speed - params_.geometry_speed_low) /
        (params_.geometry_speed_high - params_.geometry_speed_low));
      // Preview yaw stays meaningful at a standing start. Nominal speed, not
      // the slowed player/output speed, controls the derivative contribution.
      heading = blendHeading(command_.yaw, geometry_.tangent_yaw, weight);
      curvature = weight * geometry_.curvature;
      diagnostic.geometry_weight = weight;
    } else if (reference >= params_.heading_speed) {
      const double weight = smoothstep((reference - params_.geometry_speed_low) /
        (params_.geometry_speed_high - params_.geometry_speed_low));
      const double tangent = std::atan2(command_.velocity.y, command_.velocity.x);
      heading = blendHeading(command_.yaw, tangent, weight);
      curvature = weight * (command_.velocity.x * command_.acceleration.y -
                   command_.velocity.y * command_.acceleration.x) /
        (reference * reference * reference);
      diagnostic.geometry_weight = weight;
    } else {
      blending_heading_ = false;
    }

    const double c = std::cos(heading);
    const double s = std::sin(heading);
    const double along_correction = params_.pos_gain * (c * dx + s * dy);
    const double cross_track = -s * dx + c * dy;
    const double heading_correction = std::atan2(cross_track, params_.heading_lookahead);
    const double heading_error = wrap(heading + heading_correction - yawOf(odom_.orientation));
    steering = std::clamp(params_.yaw_gain * heading_error, -params_.max_wz, params_.max_wz);
    diagnostic.curvature = curvature;
    diagnostic.heading_error = heading_error;
    diagnostic.along_error = c * dx + s * dy;
    diagnostic.cross_error = cross_track;
    // This is an absolute speed budget, independent of the warped reference
    // speed and the output ramp. A frozen player can still turn and recover.
    double motion_cap = params_.max_vx * headingScale(std::abs(heading_error));
    if (std::abs(curvature) > 1e-6) {
      // Solve |steering + curvature * vx| <= max_wz for forward motion.
      const double yaw_budget = params_.max_wz - std::copysign(1.0, curvature) * steering;
      motion_cap = std::min(motion_cap, yaw_budget / std::abs(curvature));
    }
    if (matching_geometry) {
      out.tracking_trajectory_id = geometry_.trajectory_id;
      out.tracking_speed_limit = motion_cap;
    }
    diagnostic.tracking_cap = motion_cap;

    if (speed_limit_ > 0.0) {
      const double budget = endpoint ? params_.max_vx :
        std::max(1.25 * reference, std::min(params_.catch_up_speed, along_correction));
      const double feedforward = params_.vel_gain * reference;
      const double correction = std::max(along_correction, -0.5 * feedforward);
      double speed_cap = std::min(motion_cap, speed_limit_);
      target.vx = std::min(std::clamp(feedforward + correction, 0.0, budget), speed_cap);
      if (endpoint) {
        // Aim inside the measured arrival disk rather than asymptotically at
        // its boundary. Only terminal capture uses this distance calculation.
        const double remaining = std::max(0.0, goal_distance - 0.5 * capture_distance);
        target.vx = terminalSpeed(target.vx, remaining, dt, linear_limits);
      }
    }
  }

  out.twist.vx = linear_shaper_.advance(target.vx, dt, linear_limits);
  if (!at_goal && speed_limit_ > 0.0)
    target.wz = std::clamp(steering + curvature * out.twist.vx, -params_.max_wz, params_.max_wz);
  out.twist.wz = angular_shaper_.advance(target.wz, dt, angular_limits);
  diagnostic.target_vx = target.vx;
  diagnostic.target_wz = target.wz;
  diagnostic.output_vx = out.twist.vx;
  diagnostic.output_wz = out.twist.wz;
  diagnostic.linear_accel = linear_shaper_.acceleration();
  diagnostic.angular_accel = angular_shaper_.acceleration();
  char text[128];
  if (at_goal && out.twist.vx == 0.0 && out.twist.wz == 0.0) {
    std::snprintf(text, sizeof(text), "hold: within %.2fm of the command", goal_distance);
  } else {
    std::snprintf(text, sizeof(text), "track %s vx=%.2f wz=%.2f dist=%.2f",
                  command_.topic.c_str(), out.twist.vx, out.twist.wz, std::hypot(dx, dy));
  }
  out.status = text;
  return out;
}

}  // namespace qdog
