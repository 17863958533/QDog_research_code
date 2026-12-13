#include <algorithm>
#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "qdog_controller_core.hpp"

namespace
{
constexpr double kPeriod = 1.0 / 50.0;
constexpr double kTolerance = 1e-9;
constexpr double kHalfPi = 1.5707963267948966;

struct ControllerFixture : public ::testing::Test
{
  double now{10.0};
  qdog::QdogControllerCore controller;

  qdog::OdomSample odom(double yaw = 0.0, double stamp = -1.0) const
  {
    qdog::OdomSample sample;
    sample.orientation = {std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)};
    sample.stamp = stamp < 0.0 ? now : stamp;
    sample.received = now;
    sample.valid = true;
    return sample;
  }

  qdog::CommandSample command(double x = 1.0, double speed = 0.30) const
  {
    qdog::CommandSample sample;
    sample.position.x = x;
    sample.velocity.x = speed;
    sample.trajectory_flag = 1;
    sample.stamp = now;
    sample.received = now;
    sample.topic = "/position_cmd";
    sample.valid = true;
    return sample;
  }

  void freshInputs(double yaw = 0.0)
  {
    controller.setOdom(odom(yaw));
    controller.setCloudStamp(now, now);
  }

  void SetUp() override
  {
    freshInputs();
  }

  qdog::ControlOutput step(double speed, double yaw = 0.0, double x = 1.0)
  {
    now += kPeriod;
    freshInputs(yaw);
    controller.setCommand(command(x, speed));
    return controller.tick(now);
  }

  qdog::ControlOutput curvedStep(double curvature, double yaw)
  {
    constexpr double speed = 0.60;
    now += kPeriod;
    freshInputs(yaw);
    auto curved = command(1.0, speed);
    curved.acceleration.y = curvature * speed * speed;
    controller.setCommand(curved);
    return controller.tick(now);
  }

  qdog::ControlOutput geometryStep(double tangent, double curvature, double yaw,
                                   double speed, bool complete = false,
                                   double nominal_speed = 0.60,
                                   double preview_yaw = NAN, int trajectory_id = 42)
  {
    now += kPeriod;
    freshInputs(yaw);
    auto sample = command(0.0, speed);
    sample.trajectory_id = trajectory_id;
    sample.yaw = std::isnan(preview_yaw) ? tangent : preview_yaw;
    controller.setCommand(sample);
    qdog::TrajectoryGeometrySample geometry;
    geometry.trajectory_id = trajectory_id;
    geometry.tangent_yaw = tangent;
    geometry.curvature = curvature;
    geometry.nominal_speed = nominal_speed;
    geometry.stamp = geometry.received = now;
    geometry.geometry_valid = true;
    geometry.complete = complete;
    controller.setTrajectoryGeometry(geometry);
    return controller.tick(now);
  }
};

TEST_F(ControllerFixture, NoCommandIsStationary)
{
  const auto out = controller.tick(now);
  EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.twist.wz, 0.0);
}

TEST_F(ControllerFixture, StopFlagsAndCancelResetMotionImmediately)
{
  const auto moving = step(0.30, 0.2);
  ASSERT_GT(moving.twist.vx, 0.0);
  ASSERT_LT(moving.twist.wz, 0.0);

  auto stop = command();
  stop.trajectory_flag = 4;
  controller.setCommand(stop);
  const auto halted = controller.tick(now);
  EXPECT_DOUBLE_EQ(halted.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(halted.twist.wz, 0.0);

  ASSERT_GT(step(0.30).twist.vx, 0.0);
  controller.cancel();
  const auto cancelled = controller.tick(now);
  EXPECT_DOUBLE_EQ(cancelled.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(cancelled.twist.wz, 0.0);
}

TEST_F(ControllerFixture, RejectsStaleFutureAndZeroSamples)
{
  for (double stamp : {9.0, 12.0, 0.0}) {
    freshInputs();
    auto invalid = command();
    invalid.stamp = stamp;
    controller.setCommand(invalid);
    EXPECT_DOUBLE_EQ(controller.tick(now).twist.vx, 0.0);

    controller.setCommand(command());
    controller.setOdom(odom(0.0, stamp));
    EXPECT_DOUBLE_EQ(controller.tick(now).twist.vx, 0.0);

    freshInputs();
    controller.setCloudStamp(stamp, now);
    EXPECT_DOUBLE_EQ(controller.tick(now).twist.vx, 0.0);
  }
}

TEST_F(ControllerFixture, ForwardAccelerationAndBrakingAreRateLimited)
{
  double previous = 0.0;
  for (int i = 0; i < 100; ++i) {
    const double vx = step(0.60).twist.vx;
    EXPECT_GE(vx, previous);
    EXPECT_LE(vx - previous, 0.5 * kPeriod + kTolerance);
    previous = vx;
  }
  EXPECT_NEAR(previous, 0.60, kTolerance);

  for (int i = 0; i < 100; ++i) {
    const double vx = step(0.13).twist.vx;
    EXPECT_LE(vx, previous);
    EXPECT_LE(previous - vx, 0.6 * kPeriod + kTolerance);
    previous = vx;
  }
  EXPECT_NEAR(previous, 0.18, kTolerance);
}

TEST_F(ControllerFixture, LiveSpeedChangesKeepTheExistingRamp)
{
  double previous = 0.0;
  for (int i = 0; i < 100; ++i)
    previous = step(1.0).twist.vx;
  ASSERT_NEAR(previous, 0.6, kTolerance);

  qdog::ControllerParams tuned;
  tuned.max_vx = 1.0;
  controller.setParams(tuned);
  for (int i = 0; i < 100; ++i) {
    const double speed = step(1.0).twist.vx;
    EXPECT_GE(speed, previous);
    EXPECT_LE(speed - previous, tuned.linear_accel * kPeriod + kTolerance);
    previous = speed;
  }
  EXPECT_NEAR(previous, 1.0, kTolerance);

  tuned.max_vx = 0.4;
  controller.setParams(tuned);
  for (int i = 0; i < 100; ++i) {
    const double speed = step(1.0).twist.vx;
    EXPECT_LE(speed, previous + kTolerance);
    EXPECT_LE(previous - speed, tuned.linear_decel * kPeriod + kTolerance);
    previous = speed;
  }
  EXPECT_NEAR(previous, 0.4, kTolerance);
}

TEST_F(ControllerFixture, LiveTuningKeepsPlannerLimitAndTrajectoryGeometry)
{
  controller.setSpeedLimit(0.25);
  for (int i = 0; i < 100; ++i)
    geometryStep(0.0, 0.0, 0.0, 0.6);
  qdog::ControllerParams tuned;
  tuned.max_vx = 1.0;
  controller.setParams(tuned);
  const auto out = controller.tick(now);
  EXPECT_NEAR(out.twist.vx, 0.25, kTolerance);
  EXPECT_EQ(out.tracking_trajectory_id, 42);
  EXPECT_NEAR(out.tracking_speed_limit, 1.0, kTolerance);
}

TEST_F(ControllerFixture, LiveTuningKeepsTheMeasuredArrivalGoal)
{
  controller.setGoal({0.04, 0.0, 0.0});
  auto sample = command(0.04, 0.0);
  sample.trajectory_id = 42;
  controller.setCommand(sample);
  qdog::TrajectoryGeometrySample geometry;
  geometry.trajectory_id = 42;
  geometry.stamp = geometry.received = now;
  geometry.geometry_valid = geometry.complete = true;
  controller.setTrajectoryGeometry(geometry);
  qdog::ControllerParams tuned;
  tuned.max_vx = 1.0;
  controller.setParams(tuned);
  const auto out = controller.tick(now);
  EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
  EXPECT_NE(out.status.find("hold: within"), std::string::npos);
}

TEST_F(ControllerFixture, TurnYawRateReversesContinuously)
{
  for (int i = 0; i < 20; ++i)
    EXPECT_DOUBLE_EQ(step(0.30, 1.0).twist.vx, 0.0);

  double previous = controller.tick(now).twist.wz;
  ASSERT_LT(previous, 0.0);
  for (int i = 0; i < 100; ++i) {
    const auto out = step(0.30, -1.0);
    EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
    EXPECT_LE(std::abs(out.twist.wz - previous), kPeriod + kTolerance);
    previous = out.twist.wz;
  }
  EXPECT_GT(previous, 0.0);
}

TEST_F(ControllerFixture, CurvatureReducesForwardSpeedAndAddsYawFeedforward)
{
  qdog::ControlOutput out;
  for (int i = 0; i < 150; ++i)
    out = curvedStep(3.0, 0.0);
  EXPECT_NEAR(out.twist.vx, 0.20, kTolerance);
  EXPECT_NEAR(out.twist.wz, 0.60, kTolerance);
}

TEST_F(ControllerFixture, SteeringWithCurvatureReducesAvailableYawBudget)
{
  for (const double sign : {-1.0, 1.0}) {
    controller.cancel();
    qdog::ControlOutput out;
    for (int i = 0; i < 150; ++i)
      out = curvedStep(sign * 2.0, -sign * 0.20);

    EXPECT_NEAR(out.twist.vx, 0.15, kTolerance);
    EXPECT_NEAR(out.twist.wz, sign * 0.60, kTolerance);
  }
}

TEST_F(ControllerFixture, SteeringAgainstCurvatureLeavesMoreYawBudget)
{
  for (const double sign : {-1.0, 1.0}) {
    controller.cancel();
    qdog::ControlOutput out;
    for (int i = 0; i < 150; ++i)
      out = curvedStep(sign * 2.0, sign * 0.20);

    EXPECT_NEAR(out.twist.vx, 0.45, kTolerance);
    EXPECT_NEAR(out.twist.wz, sign * 0.60, kTolerance);
  }
}

TEST_F(ControllerFixture, FrozenPlayerCanTurnAndReopenTheLongitudinalLimit)
{
  const auto turning = geometryStep(kHalfPi, 0.0, 0.0, 0.0);
  EXPECT_EQ(turning.tracking_trajectory_id, 42);
  EXPECT_DOUBLE_EQ(turning.tracking_speed_limit, 0.0);
  EXPECT_DOUBLE_EQ(turning.twist.vx, 0.0);
  EXPECT_GT(turning.twist.wz, 0.0);

  const auto aligned = geometryStep(kHalfPi, 0.0, kHalfPi, 0.0);
  EXPECT_EQ(aligned.tracking_trajectory_id, 42);
  EXPECT_NEAR(aligned.tracking_speed_limit, 0.60, kTolerance);
  EXPECT_DOUBLE_EQ(aligned.twist.vx, 0.0);
}

TEST_F(ControllerFixture, CurveFeedbackIsAbsoluteAcrossPlaybackRates)
{
  for (const double warped_speed : {0.0, 0.01, 0.20, 0.60}) {
    const auto out = geometryStep(0.0, 2.0, 0.0, warped_speed);
    EXPECT_EQ(out.tracking_trajectory_id, 42);
    EXPECT_NEAR(out.tracking_speed_limit, 0.30, kTolerance);
    EXPECT_LT(out.twist.vx, out.tracking_speed_limit);
  }
}

TEST_F(ControllerFixture, UnmatchedOrStaleGeometryUsesTheLegacyReference)
{
  auto sample = command();
  sample.trajectory_id = 42;
  controller.setCommand(sample);
  for (const bool stale : {false, true}) {
    qdog::TrajectoryGeometrySample geometry;
    geometry.trajectory_id = stale ? 42 : 41;
    geometry.tangent_yaw = kHalfPi;
    geometry.curvature = 2.0;
    geometry.nominal_speed = 0.60;
    geometry.stamp = stale ? now - 0.5 : now;
    geometry.received = now;
    geometry.geometry_valid = true;
    controller.setTrajectoryGeometry(geometry);
    const auto out = controller.tick(now);
    EXPECT_EQ(out.tracking_trajectory_id, 0);
    EXPECT_GT(out.twist.vx, 0.0);
    EXPECT_DOUBLE_EQ(out.twist.wz, 0.0);
  }
}

TEST_F(ControllerFixture, CompletionRatherThanFrozenReferenceActivatesTerminalCapture)
{
  controller.setGoal({0.0, 0.0, 0.0});
  const auto tracking = geometryStep(kHalfPi, 0.0, 0.0, 0.0);
  EXPECT_GT(tracking.twist.wz, 0.0);
  EXPECT_EQ(tracking.status.find("within"), std::string::npos);

  qdog::ControlOutput complete;
  for (int i = 0; i < 100; ++i)
    complete = geometryStep(kHalfPi, 0.0, 0.0, 0.0, true);
  EXPECT_EQ(complete.tracking_trajectory_id, 0);
  EXPECT_DOUBLE_EQ(complete.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(complete.twist.wz, 0.0);
  EXPECT_EQ(complete.status.find("hold: within"), 0u);
}

TEST_F(ControllerFixture, LowSpeedSampleNearBodyIsStillTracking)
{
  controller.setGoal({3.0, 0.0, 0.0});
  const auto moving = step(0.004, 0.0, 0.04);
  EXPECT_GT(moving.twist.vx, 0.0);
  EXPECT_LT(moving.twist.vx, 0.06);
  EXPECT_EQ(moving.status.find("within"), std::string::npos);
}

TEST_F(ControllerFixture, ReferenceBehindTheBodySlowsWithoutReversingOrStopping)
{
  qdog::ControlOutput out;
  for (int i = 0; i < 100; ++i)
    out = step(0.20, 0.0, -0.20);

  EXPECT_NEAR(out.twist.vx, 0.10, kTolerance);
}

TEST_F(ControllerFixture, StationaryReferenceHasNoForcedSpeedFloor)
{
  qdog::ControlOutput out;
  for (int i = 0; i < 100; ++i)
    out = step(0.0, 0.0, 0.01);

  EXPECT_NEAR(out.twist.vx, 0.012, kTolerance);
  EXPECT_EQ(out.status.find("within"), std::string::npos);
}

TEST_F(ControllerFixture, PassingNearFinalCoordinatesDoesNotBrakeAnActiveSegment)
{
  controller.setGoal({0.01, 0.0, 0.0});
  qdog::ControlOutput out;
  for (int i = 0; i < 100; ++i)
    out = step(0.20);
  EXPECT_GT(out.twist.vx, 0.20);
  EXPECT_EQ(out.status.find("within"), std::string::npos);
}

TEST_F(ControllerFixture, OnlyTerminalTargetSettlesAtFinalGoal)
{
  controller.setGoal({0.08, 0.0, 0.0});
  qdog::ControlOutput out;
  for (int i = 0; i < 100; ++i)
    out = step(0.30);

  const double before = out.twist.vx;
  out = step(0.0, 0.0, 0.08);
  EXPECT_GT(out.twist.vx, 0.0);
  // Braking begins with a jerk ramp rather than an immediate -0.6 m/s^2.
  EXPECT_GT(before - out.twist.vx, 0.0);
  EXPECT_LE(before - out.twist.vx, 0.5 * 2.5 * kPeriod * kPeriod + kTolerance);
  for (int i = 0; i < 150; ++i)
    out = step(0.0, 0.0, 0.08);

  EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
  EXPECT_EQ(out.status.find("hold: within"), 0u);
}

TEST_F(ControllerFixture, TerminalCatchupContinuesIntoPlannerArrivalRadius)
{
  controller.setGoal({0.15, 0.0, 0.0});
  const auto out = step(0.0, 0.0, 0.15);
  EXPECT_GT(out.twist.vx, 0.0);
  EXPECT_EQ(out.status.find("within"), std::string::npos);
}

TEST_F(ControllerFixture, TerminalCatchupAcceleratesAndCapturesWithoutSpeedSteps)
{
  constexpr double goal = 0.60;
  controller.setGoal({goal, 0.0, 0.0});
  double x = 0.0;
  double peak = 0.0;
  double previous = 0.0;
  qdog::ControlOutput out;
  for (int i = 0; i < 400; ++i) {
    now += kPeriod;
    auto pose = odom();
    pose.position.x = x;
    controller.setOdom(pose);
    controller.setCloudStamp(now, now);
    controller.setCommand(command(goal, 0.0));
    out = controller.tick(now);

    EXPECT_LE(out.twist.vx - previous, 0.5 * kPeriod + kTolerance);
    EXPECT_LE(previous - out.twist.vx, 0.6 * kPeriod + kTolerance);
    peak = std::max(peak, out.twist.vx);
    previous = out.twist.vx;
    x += out.twist.vx * kPeriod;
  }

  EXPECT_GT(peak, 0.18);
  EXPECT_LE(std::abs(goal - x), 0.10);
  EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
  EXPECT_EQ(out.status.find("hold: within"), 0u);
}

TEST_F(ControllerFixture, PlannerZeroLimitBlocksFarTerminalCatchup)
{
  controller.setGoal({0.60, 0.0, 0.0});
  controller.setSpeedLimit(0.0);
  const auto out = step(0.0, 0.2, 0.60);
  EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.twist.wz, 0.0);
  EXPECT_EQ(out.status.find("within"), std::string::npos);
}

TEST_F(ControllerFixture, PlannerHoldSmoothlyStopsBothAxesWithoutFinishing)
{
  qdog::ControlOutput out;
  for (int i = 0; i < 20; ++i)
    out = step(0.30, 0.2);

  double previous_vx = out.twist.vx;
  double previous_wz = out.twist.wz;
  ASSERT_GT(previous_vx, 0.0);
  ASSERT_LT(previous_wz, 0.0);

  controller.setSpeedLimit(0.0);
  for (int i = 0; i < 150; ++i) {
    out = step(0.30, 0.2);
    EXPECT_LE(previous_vx - out.twist.vx, 0.6 * kPeriod + kTolerance);
    EXPECT_LE(std::abs(previous_wz - out.twist.wz), kPeriod + kTolerance);
    previous_vx = out.twist.vx;
    previous_wz = out.twist.wz;
  }

  EXPECT_DOUBLE_EQ(out.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.twist.wz, 0.0);
  EXPECT_EQ(out.status.find("within"), std::string::npos);

  controller.setSpeedLimit(0.6);
  const auto resumed = step(0.30, 0.2);
  EXPECT_NEAR(resumed.twist.vx, 0.5 * 2.5 * kPeriod * kPeriod, kTolerance);
}

TEST_F(ControllerFixture, PlannerLimitControlsSteadySpeed)
{
  controller.setSpeedLimit(0.12);
  for (int i = 0; i < 100; ++i)
    step(0.30);

  // A synchronous planner solve can suppress cap updates while playback
  // keeps publishing a valid trajectory. The controller uses the same cap.
  for (int i = 0; i < 35; ++i)
    EXPECT_NEAR(step(0.30).twist.vx, 0.12, kTolerance);
}

TEST_F(ControllerFixture, RememberedPlannerCapDoesNotKeepAStaleCommandMoving)
{
  controller.setSpeedLimit(0.30);
  const auto moving = step(0.30, 0.2);
  ASSERT_GT(moving.twist.vx, 0.0);
  ASSERT_LT(moving.twist.wz, 0.0);

  now += 0.31;
  freshInputs(0.2);
  const auto stopped = controller.tick(now);
  EXPECT_DOUBLE_EQ(stopped.twist.vx, 0.0);
  EXPECT_DOUBLE_EQ(stopped.twist.wz, 0.0);
  EXPECT_EQ(stopped.status, "hold: command stale or stopped");
}

TEST_F(ControllerFixture, HeadingAcrossPiUsesTheShortTurn)
{
  constexpr double kPi = 3.141592653589793;
  freshInputs(kPi - 0.01);
  auto sample = command();
  sample.position = {-1.0, -0.01, 0.0};
  sample.velocity = {-0.3, -0.003, 0.0};
  controller.setCommand(sample);
  const auto out = controller.tick(now);
  EXPECT_GT(out.twist.vx, 0.0);
  EXPECT_GT(out.twist.wz, 0.0);
}

TEST_F(ControllerFixture, FormerRecoveryBoundaryHasOneContinuousSpeedCurve)
{
  geometryStep(0.0, 0.0, -0.710, 0.30);
  const auto before = geometryStep(0.0, 0.0, -0.515, 0.30);
  const auto after = geometryStep(0.0, 0.0, -0.525, 0.30);
  EXPECT_GT(before.tracking_speed_limit, 0.25);
  EXPECT_LT(after.tracking_speed_limit, before.tracking_speed_limit);
  EXPECT_LT(std::abs(after.tracking_speed_limit - before.tracking_speed_limit), 0.03);

  for (const double boundary : {0.35, 0.52, 0.70}) {
    const auto left = geometryStep(0.0, 0.0, -boundary + 1e-5, 0.30);
    const auto right = geometryStep(0.0, 0.0, -boundary - 1e-5, 0.30);
    EXPECT_LE(right.tracking_speed_limit, left.tracking_speed_limit);
    EXPECT_LT(std::abs(left.tracking_speed_limit - right.tracking_speed_limit), 1e-4);
  }
}

TEST_F(ControllerFixture, LowNominalSpeedUsesPreviewInsteadOfIllConditionedGeometry)
{
  qdog::ControlOutput out;
  for (int i = 0; i < 100; ++i)
    out = geometryStep(kHalfPi, 62.5, 0.0, 0.04, false, 0.04, 0.0);
  EXPECT_NEAR(out.tracking_speed_limit, 0.60, kTolerance);
  EXPECT_NEAR(out.twist.vx, 0.04, kTolerance);
  EXPECT_NEAR(out.twist.wz, 0.0, kTolerance);
}

TEST_F(ControllerFixture, GeometryConfidenceDependsOnNominalRatherThanPlayedSpeed)
{
  for (const double played : {0.0, 0.005, 0.10, 0.30}) {
    const auto out = geometryStep(0.0, 2.0, 0.0, played, false, 0.60);
    EXPECT_NEAR(out.tracking_speed_limit, 0.30, kTolerance);
    EXPECT_NEAR(out.diagnostics.geometry_weight, 1.0, kTolerance);
  }
  const auto low = geometryStep(0.0, 2.0, 0.0, 0.10, false, 0.05);
  const auto middle = geometryStep(0.0, 2.0, 0.0, 0.10, false, 0.10);
  const auto high = geometryStep(0.0, 2.0, 0.0, 0.10, false, 0.15);
  EXPECT_NEAR(low.diagnostics.geometry_weight, 0.0, kTolerance);
  EXPECT_NEAR(middle.diagnostics.geometry_weight, 0.5, kTolerance);
  EXPECT_NEAR(high.diagnostics.geometry_weight, 1.0, kTolerance);
  EXPECT_NEAR(middle.diagnostics.curvature, 1.0, kTolerance);
}

TEST_F(ControllerFixture, GeometryBlendAcrossPiKeepsTheShortHeading)
{
  constexpr double pi = 3.14159265358979323846;
  const auto out = geometryStep(-pi + 0.04, 0.0, pi, 0.10, false, 0.10, pi - 0.04);
  EXPECT_NEAR(out.diagnostics.heading_error, 0.0, 1e-9);
  EXPECT_NEAR(out.tracking_speed_limit, 0.60, kTolerance);
  EXPECT_NEAR(out.twist.wz, 0.0, kTolerance);
}

TEST_F(ControllerFixture, AntipodalGeometryBlendKeepsItsInterpolationBranch)
{
  constexpr double pi = 3.14159265358979323846;
  constexpr double epsilon = 1e-5;
  const auto before = geometryStep(pi - epsilon, 0.0, 0.5 * pi,
                                  0.10, false, 0.10, 0.0);
  const auto after = geometryStep(pi + epsilon, 0.0, 0.5 * pi,
                                 0.10, false, 0.10, 0.0);
  EXPECT_NEAR(before.diagnostics.geometry_weight, 0.5, kTolerance);
  EXPECT_NEAR(after.diagnostics.geometry_weight, 0.5, kTolerance);
  EXPECT_NEAR(before.diagnostics.heading_error, -0.5 * epsilon, kTolerance);
  EXPECT_NEAR(after.diagnostics.heading_error, 0.5 * epsilon, kTolerance);
  EXPECT_NEAR(after.diagnostics.heading_error - before.diagnostics.heading_error,
              epsilon, kTolerance);
  EXPECT_NEAR(after.tracking_speed_limit, 0.60, kTolerance);
}

TEST_F(ControllerFixture, TrajectoryIdChangeRetainsVelocityAndAcceleration)
{
  qdog::ControlOutput previous;
  for (int i = 0; i < 45; ++i)
    previous = geometryStep(0.0, 0.0, 0.0, 0.60);
  ASSERT_GT(previous.twist.vx, 0.30);
  ASSERT_GT(previous.diagnostics.linear_accel, 0.40);
  const auto next = geometryStep(0.0, 0.0, 0.0, 0.60, false, 0.60, 0.0, 43);
  EXPECT_GT(next.twist.vx, previous.twist.vx);
  EXPECT_LE(next.twist.vx - previous.twist.vx, 0.5 * kPeriod + kTolerance);
  EXPECT_NEAR(next.diagnostics.linear_accel, previous.diagnostics.linear_accel, 1e-9);
  EXPECT_EQ(next.tracking_trajectory_id, 43);
}

TEST_F(ControllerFixture, ChangingTargetsKeepBothAccelerationsJerkBounded)
{
  double previous_a = 0.0;
  double previous_alpha = 0.0;
  for (int i = 0; i < 800; ++i) {
    const int section = i / 80;
    const double speed = (section % 2 == 0) ? 0.55 : 0.12;
    const double yaw = (section % 3 == 0) ? 0.20 : -0.15;
    const auto out = geometryStep(0.0, 0.0, yaw, speed);
    EXPECT_LE(std::abs(out.diagnostics.linear_accel - previous_a), 2.5 * kPeriod + 1e-8);
    EXPECT_LE(std::abs(out.diagnostics.angular_accel - previous_alpha), 5.0 * kPeriod + 1e-8);
    EXPECT_LE(out.diagnostics.linear_accel, 0.5 + kTolerance);
    EXPECT_GE(out.diagnostics.linear_accel, -0.6 - kTolerance);
    EXPECT_LE(std::abs(out.diagnostics.angular_accel), 1.0 + kTolerance);
    previous_a = out.diagnostics.linear_accel;
    previous_alpha = out.diagnostics.angular_accel;
  }
}

TEST_F(ControllerFixture, SteadyCommandReachesCruiseWithoutPersistentFilteringLoss)
{
  qdog::ControlOutput out;
  for (int i = 0; i < 300; ++i)
    out = geometryStep(0.0, 0.0, 0.0, 0.60);
  EXPECT_NEAR(out.twist.vx, 0.60, kTolerance);
  EXPECT_NEAR(out.diagnostics.linear_accel, 0.0, kTolerance);
  EXPECT_NEAR(out.twist.wz, 0.0, kTolerance);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
