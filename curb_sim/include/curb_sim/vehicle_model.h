#pragma once

#include <string>
#include <vector>

/**
 * @file
 * @brief ROS-independent parts of the simulated vehicle: command limits of an
 * Ackermann vehicle and the odometry frame.
 *
 * The Gazebo model is moved kinematically (gazebo_ros_planar_move): it follows
 * every velocity command exactly. CommandLimiter adds the limits of a car-like
 * vehicle on top: bounded speed and acceleration, and a yaw rate that a
 * steering angle within the steering limit can produce at that speed (no
 * turning in place).
 */

namespace curb_sim {

/// Limits of the simulated vehicle.
struct VehicleLimits {
  double wheelbase = 0.55;            ///< [m], > 0
  double max_steering_angle = 0.6;    ///< [rad], in (0, pi/2)
  double max_speed = 1.5;             ///< forward [m/s], >= 0
  double max_reverse_speed = 0.5;     ///< backward [m/s], >= 0
  double max_acceleration = 1.0;      ///< [m/s^2], > 0
};

/// Returns one message per broken rule of @p limits (empty when valid).
std::vector<std::string> validate(const VehicleLimits& limits);

/// Velocity command: forward speed and yaw rate.
struct VelocityCommand {
  double speed = 0.0;     ///< [m/s]
  double yaw_rate = 0.0;  ///< [rad/s]
};

/**
 * @brief Applies the limits of VehicleLimits to velocity commands.
 *
 * The curvature yaw_rate / speed of the target is kept (a steering angle),
 * clamped to tan(max_steering_angle) / wheelbase. The speed is clamped to
 * [-max_reverse_speed, max_speed] and then rate limited by max_acceleration.
 * The yaw rate of the output is the clamped curvature times the output speed,
 * so a target with zero speed gives zero yaw rate. Non-finite target values
 * count as 0.
 */
class CommandLimiter {
 public:
  explicit CommandLimiter(const VehicleLimits& limits);

  /// Limited command after a time step of @p dt seconds (a negative dt counts as 0).
  VelocityCommand update(const VelocityCommand& target, double dt);

  /// Speed of the last output [m/s].
  double speed() const { return speed_; }

  /// Sets the speed of the last output to 0.
  void reset() { speed_ = 0.0; }

 private:
  VehicleLimits limits_;
  double max_curvature_;
  double speed_ = 0.0;
};

/// Planar pose: position and yaw.
struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;  ///< [rad], in (-pi, pi]
};

/**
 * @brief Pose of @p pose in the frame of @p origin.
 *
 * The frame of @p origin is the frame at its position, rotated by its yaw
 * only (z up), as an odom frame that starts at the first pose of the vehicle.
 */
Pose2D relativePose(const Pose2D& origin, const Pose2D& pose);

/// Yaw of the quaternion (x, y, z, w), in (-pi, pi].
double yawFromQuaternion(double x, double y, double z, double w);

}  // namespace curb_sim
