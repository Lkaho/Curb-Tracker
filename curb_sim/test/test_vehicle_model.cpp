#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "curb_sim/vehicle_model.h"

namespace curb_sim {
namespace {

constexpr double kEps = 1e-9;

// Runs the limiter long enough to reach any reachable speed.
VelocityCommand settle(CommandLimiter& limiter, const VelocityCommand& target) {
  VelocityCommand out;
  for (int i = 0; i < 100; ++i) {
    out = limiter.update(target, 0.1);
  }
  return out;
}

TEST(VehicleLimits, DefaultsAreValid) { EXPECT_TRUE(validate(VehicleLimits{}).empty()); }

TEST(VehicleLimits, EveryBrokenRuleIsReported) {
  VehicleLimits limits;
  limits.wheelbase = 0.0;
  limits.max_steering_angle = 2.0;
  limits.max_speed = -1.0;
  limits.max_reverse_speed = -1.0;
  limits.max_acceleration = 0.0;
  EXPECT_EQ(validate(limits).size(), 5u);
}

TEST(CommandLimiter, SpeedIsRateLimited) {
  CommandLimiter limiter(VehicleLimits{});
  EXPECT_NEAR(limiter.update({1.0, 0.0}, 0.1).speed, 0.1, kEps);
  EXPECT_NEAR(limiter.update({1.0, 0.0}, 0.1).speed, 0.2, kEps);
  EXPECT_NEAR(settle(limiter, {1.0, 0.0}).speed, 1.0, kEps);
  // Braking is limited the same way.
  EXPECT_NEAR(limiter.update({0.0, 0.0}, 0.1).speed, 0.9, kEps);
}

TEST(CommandLimiter, SpeedIsClamped) {
  CommandLimiter limiter(VehicleLimits{});
  EXPECT_NEAR(settle(limiter, {5.0, 0.0}).speed, 1.5, kEps);
  EXPECT_NEAR(settle(limiter, {-5.0, 0.0}).speed, -0.5, kEps);
}

TEST(CommandLimiter, CurvatureIsClampedToTheSteeringLimit) {
  CommandLimiter limiter(VehicleLimits{});
  const double max_curvature = std::tan(0.461) / 0.65;
  EXPECT_NEAR(settle(limiter, {1.0, 10.0}).yaw_rate, max_curvature, kEps);
  EXPECT_NEAR(settle(limiter, {1.0, -10.0}).yaw_rate, -max_curvature, kEps);
}

TEST(CommandLimiter, CurvatureIsKeptWhileTheSpeedIsLimited) {
  CommandLimiter limiter(VehicleLimits{});
  // Curvature 0.5 1/m; the first output speed is 0.1 m/s.
  const VelocityCommand out = limiter.update({1.0, 0.5}, 0.1);
  EXPECT_NEAR(out.speed, 0.1, kEps);
  EXPECT_NEAR(out.yaw_rate, 0.05, kEps);
}

TEST(CommandLimiter, NoTurningInPlace) {
  CommandLimiter limiter(VehicleLimits{});
  const VelocityCommand out = settle(limiter, {0.0, 1.0});
  EXPECT_EQ(out.speed, 0.0);
  EXPECT_EQ(out.yaw_rate, 0.0);
}

TEST(CommandLimiter, ReverseKeepsTheCurvature) {
  CommandLimiter limiter(VehicleLimits{});
  // Curvature -0.5 1/m (yaw rate / speed); speed -0.1 m/s after one step.
  const VelocityCommand out = limiter.update({-0.3, 0.15}, 0.1);
  EXPECT_NEAR(out.speed, -0.1, kEps);
  EXPECT_NEAR(out.yaw_rate, 0.05, kEps);
}

TEST(CommandLimiter, NonFiniteValuesCountAsZero) {
  CommandLimiter limiter(VehicleLimits{});
  settle(limiter, {1.0, 0.0});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  VelocityCommand out = limiter.update({1.0, inf}, 0.1);
  EXPECT_NEAR(out.speed, 1.0, kEps);
  EXPECT_EQ(out.yaw_rate, 0.0);
  out = limiter.update({nan, 0.0}, 0.1);
  EXPECT_NEAR(out.speed, 0.9, kEps);
  out = limiter.update({0.0, 0.0}, nan);
  EXPECT_NEAR(out.speed, 0.9, kEps);
}

TEST(CommandLimiter, NegativeTimeStepCountsAsZero) {
  CommandLimiter limiter(VehicleLimits{});
  EXPECT_EQ(limiter.update({1.0, 0.0}, -1.0).speed, 0.0);
}

TEST(CommandLimiter, ResetStopsImmediately) {
  CommandLimiter limiter(VehicleLimits{});
  settle(limiter, {1.0, 0.0});
  limiter.reset();
  EXPECT_EQ(limiter.speed(), 0.0);
}

TEST(RelativePose, TranslationOnly) {
  const Pose2D relative = relativePose({-28.0, 3.35, 0.0, 0.0}, {-27.0, 3.35, 0.0, 0.0});
  EXPECT_NEAR(relative.x, 1.0, kEps);
  EXPECT_NEAR(relative.y, 0.0, kEps);
  EXPECT_NEAR(relative.yaw, 0.0, kEps);
}

TEST(RelativePose, RotatedOrigin) {
  const Pose2D relative =
      relativePose({1.0, 1.0, 0.5, M_PI / 2}, {1.0, 3.0, 0.7, M_PI / 2 + 0.1});
  EXPECT_NEAR(relative.x, 2.0, kEps);
  EXPECT_NEAR(relative.y, 0.0, kEps);
  EXPECT_NEAR(relative.z, 0.2, kEps);
  EXPECT_NEAR(relative.yaw, 0.1, kEps);
}

TEST(RelativePose, YawIsNormalized) {
  const Pose2D relative = relativePose({0.0, 0.0, 0.0, 3.0}, {0.0, 0.0, 0.0, -3.0});
  EXPECT_NEAR(relative.yaw, 2.0 * M_PI - 6.0, kEps);
}

TEST(YawFromQuaternion, Values) {
  EXPECT_NEAR(yawFromQuaternion(0.0, 0.0, std::sin(0.5), std::cos(0.5)), 1.0, kEps);
  EXPECT_NEAR(yawFromQuaternion(0.0, 0.0, 1.0, 0.0), M_PI, kEps);
  EXPECT_NEAR(yawFromQuaternion(0.0, 0.0, 0.0, 1.0), 0.0, kEps);
}

}  // namespace
}  // namespace curb_sim
