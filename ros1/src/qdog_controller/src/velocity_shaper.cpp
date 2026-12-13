#include "velocity_shaper.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace qdog
{
namespace
{

struct Segment
{
  double duration;
  double jerk;
};

struct Profile
{
  std::array<Segment, 3> segments{};
  int size{0};

  void append(double duration, double jerk)
  {
    if (duration > 0.0) segments[size++] = {duration, jerk};
  }
};

Profile velocityProfile(double velocity, double acceleration, double target,
                        const MotionLimits & limits)
{
  // The switching surface includes the velocity still accumulated while
  // returning the existing acceleration to zero. This also handles targets
  // behind that surface, where an initial overshoot is physically unavoidable.
  const double braking_velocity = velocity +
    acceleration * std::abs(acceleration) / (2.0 * limits.jerk);
  const double direction = target >= braking_velocity ? 1.0 : -1.0;
  const double delta = direction * (target - velocity);
  const double initial_accel = direction * acceleration;
  const double accel_limit = direction > 0.0 ? limits.positive_accel : limits.negative_accel;
  const double peak = std::min(accel_limit,
    std::sqrt(std::max(0.0, limits.jerk * delta + 0.5 * initial_accel * initial_accel)));

  Profile profile;
  const double ramp_direction = peak >= initial_accel ? 1.0 : -1.0;
  const double ramp_time = std::abs(peak - initial_accel) / limits.jerk;
  profile.append(ramp_time, direction * ramp_direction * limits.jerk);

  const double ramp_delta = ramp_direction *
    (peak * peak - initial_accel * initial_accel) / (2.0 * limits.jerk);
  const double release_delta = peak * peak / (2.0 * limits.jerk);
  // If a limit is changed below the current acceleration, the first ramp
  // approaches the new limit continuously; no acceleration state is clipped.
  const double cruise_time = peak > 0.0 ? (delta - ramp_delta - release_delta) / peak : 0.0;
  profile.append(cruise_time, 0.0);
  profile.append(peak / limits.jerk, -direction * limits.jerk);
  return profile;
}

double integrate(double & velocity, double & acceleration, double jerk, double dt)
{
  const double displacement = velocity * dt + 0.5 * acceleration * dt * dt +
    jerk * dt * dt * dt / 6.0;
  velocity += acceleration * dt + 0.5 * jerk * dt * dt;
  acceleration += jerk * dt;
  return displacement;
}

}  // namespace

void VelocityShaper::reset(double velocity, double acceleration)
{
  velocity_ = velocity;
  acceleration_ = acceleration;
  last_displacement_ = 0.0;
}

double VelocityShaper::advance(double target_velocity, double dt, const MotionLimits & limits)
{
  last_displacement_ = 0.0;
  if (dt == 0.0) return velocity_;

  const Profile profile = velocityProfile(velocity_, acceleration_, target_velocity, limits);
  double remaining = dt;
  for (int index = 0; index < profile.size; ++index)
  {
    const Segment & segment = profile.segments[index];
    const double elapsed = std::min(remaining, segment.duration);
    last_displacement_ += integrate(velocity_, acceleration_, segment.jerk, elapsed);
    remaining -= elapsed;
    if (elapsed < segment.duration) return velocity_;
  }

  // The entire analytic profile has finished: these are its exact endpoint
  // conditions, rather than a per-tick velocity clamp during acceleration.
  velocity_ = target_velocity;
  acceleration_ = 0.0;
  last_displacement_ += target_velocity * remaining;
  return velocity_;
}

double VelocityShaper::stoppingDistance(const MotionLimits & limits) const
{
  const Profile profile = velocityProfile(velocity_, acceleration_, 0.0, limits);
  double velocity = velocity_;
  double acceleration = acceleration_;
  double distance = 0.0;
  for (int index = 0; index < profile.size; ++index)
  {
    const Segment & segment = profile.segments[index];
    distance += integrate(velocity, acceleration, segment.jerk, segment.duration);
  }
  return distance;
}

}  // namespace qdog
