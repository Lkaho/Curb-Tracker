#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/config.h"
#include "mpc_controller/core/mpcc.h"
#include "mpc_controller/core/solver_interface.h"
#include "mpc_controller/core/types.h"

namespace mpcc {

// Velocity command of one control cycle.
struct ControlCommand {
  double linear = 0.0;   // forward velocity [m/s]
  double angular = 0.0;  // yaw rate [rad/s]
};

// Result of MpccController::step().
struct ControllerStep {
  ControlCommand command;
  MpccSolveResult solve;  // horizons and solver statistics of the cycle
  State state;            // internal state after the cycle (v, vs and delta updated)
};

// Path-following controller: keeps the latest pose and path and runs one MPCC
// cycle per step(). Not thread-safe.
//
// The pose comes from odometry only; the internal velocity v, path velocity vs
// and steering angle delta are maintained by integrating the model with the
// first input of each horizon (the odometry twist is not used, B4).
class MpccController {
 public:
  // solver == nullptr selects OsqpInterface.
  explicit MpccController(const MpccConfig& config,
                          std::unique_ptr<SolverInterface> solver = nullptr);

  // Sets the pose of the internal state. The first call also sets
  // v = vs = initial_velocity (P24); later calls keep v, vs and delta.
  void setPose(double X, double Y, double phi);

  // Replaces the path. Returns false and keeps the previous path if
  // ArcSpline::setWayPoints rejects the waypoints.
  bool setPath(const std::vector<double>& x, const std::vector<double>& y);

  // One control cycle; nullopt unless both a pose and a path were set.
  //
  // Projects the pose on the path, solves the MPCC, then integrates the
  // internal state over Ts with the first input of the horizon and updates v,
  // vs and delta. The command (P3) uses two different velocities:
  //   linear  = integrated v, raised to initial_velocity (and vs with it) when
  //             it falls below, so the command never drops below
  //             initial_velocity;
  //   angular = horizon[0].xk.v * tan(integrated delta) / car_l.
  std::optional<ControllerStep> step();

  const ArcSpline& path() const;
  const State& state() const;
  const MpccConfig& config() const;
  bool hasPose() const;
  bool hasPath() const;

 private:
  MpccConfig config_;
  ArcSpline path_;
  Mpcc mpcc_;
  State state_{};
  bool has_pose_ = false;
  bool has_path_ = false;
};

}  // namespace mpcc
