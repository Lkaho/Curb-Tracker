#include "mpc_controller/core/controller.h"

#include <cmath>
#include <utility>

#include <Eigen/Core>

namespace mpcc {

MpccController::MpccController(const MpccConfig& config, std::unique_ptr<SolverInterface> solver)
    : config_(config), mpcc_(config, std::move(solver)) {}

void MpccController::setPose(const double X, const double Y, const double phi) {
  if (!has_pose_) {
    state_.vs = config_.model.initial_velocity;
    state_.v = config_.model.initial_velocity;
  }
  state_.X = X;
  state_.Y = Y;
  state_.phi = phi;
  has_pose_ = true;
}

bool MpccController::setPath(const std::vector<double>& x, const std::vector<double>& y) {
  if (!path_.setWayPoints(x, y)) {
    return false;
  }
  has_path_ = true;
  return true;
}

std::optional<ControllerStep> MpccController::step() {
  if (!has_pose_ || !has_path_) {
    return std::nullopt;
  }
  state_.s = path_.findS(Eigen::Vector2d(state_.X, state_.Y));
  state_.unwrap(path_.length());

  MpccSolveResult res = mpcc_.solve(state_, path_);

  const State next = mpcc_.integrator().simTimeStep(state_, res.horizon[0].uk, config_.solver.Ts);
  state_.vs = next.vs;
  state_.v = next.v;
  state_.delta = next.delta;
  const double delta = state_.delta;
  const double v = res.horizon[0].xk.v;
  if (state_.v < config_.model.initial_velocity) {
    state_.v = config_.model.initial_velocity;
    state_.vs = config_.model.initial_velocity;
  }

  ControlCommand command;
  command.linear = state_.v;
  command.angular = v * std::tan(delta) / config_.model.car_l;
  return ControllerStep{command, std::move(res), state_};
}

const ArcSpline& MpccController::path() const { return path_; }

const State& MpccController::state() const { return state_; }

const MpccConfig& MpccController::config() const { return config_; }

bool MpccController::hasPose() const { return has_pose_; }

bool MpccController::hasPath() const { return has_path_; }

}  // namespace mpcc
