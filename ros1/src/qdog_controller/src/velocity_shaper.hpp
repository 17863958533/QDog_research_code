#pragma once

namespace qdog
{

// Acceleration bounds are signed-axis magnitudes, not speed magnitudes.
// All three limits are positive. Time steps are nonnegative seconds.
struct MotionLimits
{
  double positive_accel;
  double negative_accel;
  double jerk;
};

// Online, acceleration-continuous velocity transitions. Each update replans
// from the current (velocity, acceleration), preserving both across targets.
class VelocityShaper
{
public:
  void reset(double velocity = 0.0, double acceleration = 0.0);
  double advance(double target_velocity, double dt, const MotionLimits & limits);

  double velocity() const { return velocity_; }
  double acceleration() const { return acceleration_; }
  double lastDisplacement() const { return last_displacement_; }

  // Signed displacement to velocity=0, acceleration=0 using the same profile
  // as advance(). An initially positive acceleration is ramped down, not reset.
  double stoppingDistance(const MotionLimits & limits) const;

private:
  double velocity_{0.0};
  double acceleration_{0.0};
  double last_displacement_{0.0};
};

}  // namespace qdog
