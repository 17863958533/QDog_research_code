#include "velocity_shaper.hpp"

#include <cmath>
#include <random>

#include <gtest/gtest.h>

namespace
{
constexpr double kStep = 0.02;
constexpr double kEpsilon = 1e-10;
const qdog::MotionLimits kLinear{0.5, 0.6, 2.5};
const qdog::MotionLimits kAngular{1.0, 1.0, 5.0};

void expectStepBounds(const qdog::VelocityShaper & shaper, double old_velocity,
                      double old_acceleration, double dt, const qdog::MotionLimits & limits)
{
  EXPECT_LE(shaper.acceleration(), limits.positive_accel + kEpsilon);
  EXPECT_GE(shaper.acceleration(), -limits.negative_accel - kEpsilon);
  EXPECT_LE(std::abs(shaper.acceleration() - old_acceleration), limits.jerk * dt + kEpsilon);
  EXPECT_LE(shaper.velocity() - old_velocity, limits.positive_accel * dt + kEpsilon);
  EXPECT_GE(shaper.velocity() - old_velocity, -limits.negative_accel * dt - kEpsilon);
}

TEST(VelocityShaper, ForwardStepHasAnalyticTimeAndDistance)
{
  qdog::VelocityShaper shaper;
  double distance = 0.0;
  for (int i = 0; i < 70; ++i)
  {
    const double v = shaper.velocity();
    const double a = shaper.acceleration();
    shaper.advance(0.6, kStep, kLinear);
    distance += shaper.lastDisplacement();
    expectStepBounds(shaper, v, a, kStep, kLinear);
    EXPECT_GE(shaper.velocity(), v - kEpsilon);
    EXPECT_LE(shaper.velocity(), 0.6 + kEpsilon);
  }
  EXPECT_NEAR(shaper.velocity(), 0.6, kEpsilon);
  EXPECT_NEAR(shaper.acceleration(), 0.0, kEpsilon);
  EXPECT_NEAR(distance, 0.42, kEpsilon);
}

TEST(VelocityShaper, SmallStepUsesTriangularAcceleration)
{
  qdog::VelocityShaper shaper;
  const double duration = 2.0 * std::sqrt(0.04 / kLinear.jerk);
  shaper.advance(0.04, duration, kLinear);
  EXPECT_NEAR(shaper.velocity(), 0.04, kEpsilon);
  EXPECT_NEAR(shaper.acceleration(), 0.0, kEpsilon);
  EXPECT_NEAR(shaper.lastDisplacement(), 0.02 * duration, kEpsilon);
}

TEST(VelocityShaper, NegativeVelocityRespectsNegativeAccelerationLimit)
{
  qdog::VelocityShaper shaper;
  for (int i = 0; i < 150; ++i)
  {
    const double v = shaper.velocity();
    const double a = shaper.acceleration();
    shaper.advance(-0.8, kStep, kLinear);
    expectStepBounds(shaper, v, a, kStep, kLinear);
    EXPECT_LE(shaper.velocity(), v + kEpsilon);
    EXPECT_GE(shaper.velocity(), -0.8 - kEpsilon);
  }
  EXPECT_DOUBLE_EQ(shaper.velocity(), -0.8);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
}

TEST(VelocityShaper, ChangedTargetRetainsAcceleration)
{
  qdog::VelocityShaper shaper;
  shaper.advance(0.6, 0.3, kLinear);
  EXPECT_NEAR(shaper.velocity(), 0.1, kEpsilon);
  EXPECT_NEAR(shaper.acceleration(), 0.5, kEpsilon);
  shaper.advance(-0.3, kStep, kLinear);
  EXPECT_NEAR(shaper.velocity(), 0.1095, kEpsilon);
  EXPECT_NEAR(shaper.acceleration(), 0.45, kEpsilon);
  for (int i = 0; i < 200; ++i)
  {
    const double v = shaper.velocity();
    const double a = shaper.acceleration();
    shaper.advance(-0.3, kStep, kLinear);
    expectStepBounds(shaper, v, a, kStep, kLinear);
  }
  EXPECT_DOUBLE_EQ(shaper.velocity(), -0.3);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
}

TEST(VelocityShaper, TargetAtAccelerationReleaseSurface)
{
  qdog::VelocityShaper shaper;
  shaper.reset(0.2, 0.5);
  shaper.advance(0.25, 0.2, kLinear);
  EXPECT_NEAR(shaper.velocity(), 0.25, kEpsilon);
  EXPECT_NEAR(shaper.acceleration(), 0.0, kEpsilon);
  EXPECT_NEAR(shaper.lastDisplacement(), 0.04666666666666667, kEpsilon);
}

TEST(VelocityShaper, TargetAtCurrentVelocityWithNonzeroAcceleration)
{
  qdog::VelocityShaper shaper;
  shaper.reset(0.3, 0.5);
  shaper.advance(0.3, kStep, kLinear);
  EXPECT_GT(shaper.velocity(), 0.3);
  EXPECT_NEAR(shaper.acceleration(), 0.45, kEpsilon);
  for (int i = 0; i < 100; ++i) shaper.advance(0.3, kStep, kLinear);
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.3);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
}

TEST(VelocityShaper, IntegratesAcrossAllEventsWithinOneTick)
{
  qdog::VelocityShaper shaper;
  shaper.advance(0.6, 2.0, kLinear);
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.6);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
  EXPECT_NEAR(shaper.lastDisplacement(), 0.42 + 0.6 * 0.6, kEpsilon);
}

TEST(VelocityShaper, StoppingDistanceMatchesAnalyticProfile)
{
  qdog::VelocityShaper shaper;
  shaper.reset(0.6);
  EXPECT_NEAR(shaper.stoppingDistance(kLinear), 0.372, kEpsilon);
  shaper.advance(0.0, 1.24, kLinear);
  EXPECT_NEAR(shaper.velocity(), 0.0, kEpsilon);
  EXPECT_NEAR(shaper.acceleration(), 0.0, kEpsilon);
  EXPECT_NEAR(shaper.lastDisplacement(), 0.372, kEpsilon);
}

TEST(VelocityShaper, StoppingDistanceIncludesInitialAcceleration)
{
  for (const double v : {-0.7, -0.05, 0.0, 0.05, 0.7})
    for (const double a : {-0.6, -0.25, 0.0, 0.25, 0.5})
    {
      qdog::VelocityShaper shaper;
      shaper.reset(v, a);
      const double predicted = shaper.stoppingDistance(kLinear);
      double actual = 0.0;
      for (int i = 0; i < 200; ++i)
      {
        shaper.advance(0.0, 0.017, kLinear);
        actual += shaper.lastDisplacement();
      }
      EXPECT_NEAR(actual, predicted, 1e-9) << "v=" << v << " a=" << a;
      EXPECT_DOUBLE_EQ(shaper.velocity(), 0.0);
      EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
    }
}

TEST(VelocityShaper, TickPartitionDoesNotChangeConstantTargetMotion)
{
  for (const double target : {-0.8, -0.1, 0.0, 0.01, 0.4, 1.2})
    for (const double initial_acceleration : {-0.6, -0.1, 0.0, 0.2, 0.5})
    {
      qdog::VelocityShaper whole;
      qdog::VelocityShaper partitioned;
      whole.reset(0.23, initial_acceleration);
      partitioned.reset(0.23, initial_acceleration);
      whole.advance(target, 0.73, kLinear);
      double distance = 0.0;
      for (int i = 0; i < 73; ++i)
      {
        partitioned.advance(target, 0.01, kLinear);
        distance += partitioned.lastDisplacement();
      }
      EXPECT_NEAR(whole.velocity(), partitioned.velocity(), 1e-9);
      EXPECT_NEAR(whole.acceleration(), partitioned.acceleration(), 1e-9);
      EXPECT_NEAR(whole.lastDisplacement(), distance, 1e-9);
    }
}

TEST(VelocityShaper, AngularDirectionChangesStayContinuous)
{
  qdog::VelocityShaper shaper;
  for (int i = 0; i < 1500; ++i)
  {
    const double target = i < 125 ? 0.8 : i < 250 ? -0.8 : i < 1000 ?
      0.7 * std::sin(i * 0.1) : 0.0;
    const double v = shaper.velocity();
    const double a = shaper.acceleration();
    shaper.advance(target, kStep, kAngular);
    expectStepBounds(shaper, v, a, kStep, kAngular);
  }
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.0);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
}

TEST(VelocityShaper, DeterministicTargetChangesRespectJerkAndAcceleration)
{
  std::mt19937 random(418);
  std::uniform_real_distribution<double> target(-1.2, 1.2);
  std::uniform_real_distribution<double> duration(0.001, 0.08);
  qdog::VelocityShaper shaper;
  for (int i = 0; i < 20000; ++i)
  {
    const double v = shaper.velocity();
    const double a = shaper.acceleration();
    const double dt = duration(random);
    shaper.advance(target(random), dt, kLinear);
    expectStepBounds(shaper, v, a, dt, kLinear);
    EXPECT_TRUE(std::isfinite(shaper.lastDisplacement()));
  }
  shaper.advance(0.4, 10.0, kLinear);
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.4);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
}

TEST(VelocityShaper, ReducedAccelerationLimitDoesNotResetState)
{
  qdog::VelocityShaper shaper;
  shaper.reset(0.2, 0.5);
  const qdog::MotionLimits reduced{0.25, 0.3, 2.5};
  shaper.advance(0.8, kStep, reduced);
  EXPECT_NEAR(shaper.acceleration(), 0.45, kEpsilon);
  EXPECT_NEAR(shaper.velocity(), 0.2095, kEpsilon);
  for (int i = 0; i < 200; ++i) shaper.advance(0.8, kStep, reduced);
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.8);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
}

TEST(VelocityShaper, NonnegativeTargetSequenceDoesNotCreateReverseMotion)
{
  std::mt19937 random(614);
  std::uniform_real_distribution<double> target(0.0, 0.6);
  std::uniform_real_distribution<double> duration(0.001, 0.1);
  qdog::VelocityShaper shaper;
  for (int i = 0; i < 20000; ++i)
  {
    shaper.advance(i % 17 == 0 ? 0.0 : target(random), duration(random), kLinear);
    EXPECT_GE(shaper.velocity(), -kEpsilon);
    EXPECT_LE(shaper.velocity(), 0.6 + kEpsilon);
    EXPECT_GE(shaper.stoppingDistance(kLinear), -kEpsilon);
  }
}

TEST(VelocityShaper, OneStepPlusStoppingDistanceIsMonotonicInTarget)
{
  std::mt19937 random(615);
  std::uniform_real_distribution<double> target(0.0, 0.6);
  std::uniform_real_distribution<double> duration(0.001, 0.1);
  qdog::VelocityShaper current;
  for (int sample = 0; sample < 2000; ++sample)
  {
    current.advance(sample % 17 == 0 ? 0.0 : target(random), duration(random), kLinear);
    const double dt = duration(random);
    double previous = -1.0;
    for (int candidate = 0; candidate <= 64; ++candidate)
    {
      qdog::VelocityShaper predicted = current;
      predicted.advance(0.6 * candidate / 64.0, dt, kLinear);
      const double distance = predicted.lastDisplacement() + predicted.stoppingDistance(kLinear);
      EXPECT_GE(distance, previous - kEpsilon)
        << "sample=" << sample << " candidate=" << candidate
        << " v=" << current.velocity() << " a=" << current.acceleration();
      if (candidate == 0) {
        EXPECT_NEAR(distance, current.stoppingDistance(kLinear), kEpsilon);
      }
      previous = distance;
    }
  }
}

TEST(VelocityShaper, ConstantVelocityDoesNotDrift)
{
  qdog::VelocityShaper shaper;
  shaper.reset(0.6);
  for (int i = 0; i < 100000; ++i)
  {
    shaper.advance(0.6, kStep, kLinear);
    EXPECT_DOUBLE_EQ(shaper.velocity(), 0.6);
    EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
    EXPECT_DOUBLE_EQ(shaper.lastDisplacement(), 0.6 * kStep);
  }
}

TEST(VelocityShaper, ResetAndZeroTimeHaveExplicitStateSemantics)
{
  qdog::VelocityShaper shaper;
  shaper.reset(0.2, -0.1);
  shaper.advance(0.8, 0.0, kLinear);
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.2);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), -0.1);
  EXPECT_DOUBLE_EQ(shaper.lastDisplacement(), 0.0);
  shaper.reset();
  EXPECT_DOUBLE_EQ(shaper.velocity(), 0.0);
  EXPECT_DOUBLE_EQ(shaper.acceleration(), 0.0);
  EXPECT_DOUBLE_EQ(shaper.lastDisplacement(), 0.0);
}

}  // namespace
