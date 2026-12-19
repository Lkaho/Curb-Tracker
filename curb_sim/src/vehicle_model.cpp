#include "curb_sim/vehicle_model.h"

#include <algorithm>
#include <cmath>

namespace curb_sim {

namespace {

double finiteOrZero(double value) { return std::isfinite(value) ? value : 0.0; }

double normalizeAngle(double angle) {
  angle = std::remainder(angle, 2.0 * M_PI);  // [-pi, pi]
  return angle <= -M_PI ? angle + 2.0 * M_PI : angle;
}

}  // namespace

std::vector<std::string> validate(const VehicleLimits& limits) {
  std::vector<std::string> errors;
  if (!(limits.wheelbase > 0.0)) {
    errors.push_back("wheelbase must be > 0, got " + std::to_string(limits.wheelbase));
  }
  if (!(limits.max_steering_angle > 0.0 && limits.max_steering_angle < M_PI / 2)) {
    errors.push_back("max_steering_angle must be in (0, pi/2), got " +
                     std::to_string(limits.max_steering_angle));
  }
  if (!(limits.max_speed >= 0.0)) {
    errors.push_back("max_speed must be >= 0, got " + std::to_string(limits.max_speed));
  }
  if (!(limits.max_reverse_speed >= 0.0)) {
    errors.push_back("max_reverse_speed must be >= 0, got " +
                     std::to_string(limits.max_reverse_speed));
  }
  if (!(limits.max_acceleration > 0.0)) {
    errors.push_back("max_acceleration must be > 0, got " +
                     std::to_string(limits.max_acceleration));
  }
  return errors;
}

CommandLimiter::CommandLimiter(const VehicleLimits& limits)
    : limits_(limits),
      max_curvature_(std::tan(limits.max_steering_angle) / limits.wheelbase) {}

VelocityCommand CommandLimiter::update(const VelocityCommand& target, double dt) {
  const double target_speed = finiteOrZero(target.speed);
  const double target_yaw_rate = finiteOrZero(target.yaw_rate);

  double curvature = 0.0;
  if (target_speed != 0.0) {
    curvature = std::clamp(target_yaw_rate / target_speed, -max_curvature_, max_curvature_);
  }

  const double clamped_speed =
      std::clamp(target_speed, -limits_.max_reverse_speed, limits_.max_speed);
  const double max_step = limits_.max_acceleration * std::max(finiteOrZero(dt), 0.0);
  speed_ = std::clamp(clamped_speed, speed_ - max_step, speed_ + max_step);

  return VelocityCommand{speed_, curvature * speed_};
}

Pose2D relativePose(const Pose2D& origin, const Pose2D& pose) {
  const double dx = pose.x - origin.x;
  const double dy = pose.y - origin.y;
  const double c = std::cos(origin.yaw);
  const double s = std::sin(origin.yaw);
  Pose2D result;
  result.x = c * dx + s * dy;
  result.y = -s * dx + c * dy;
  result.z = pose.z - origin.z;
  result.yaw = normalizeAngle(pose.yaw - origin.yaw);
  return result;
}

double yawFromQuaternion(double x, double y, double z, double w) {
  return normalizeAngle(std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)));
}

}  // namespace curb_sim
