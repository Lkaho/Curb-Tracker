// Copyright 2019 Alexander Liniger

// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0

// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
///////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////
// Based on C++/MPC/mpc.cpp of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#include "mpc_controller/core/mpcc.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <Eigen/Core>

#include "mpc_controller/core/osqp_interface.h"

namespace mpcc {

Stage makeStage(const State& xk, const Input& uk, const int k, const ArcSpline& track,
                const Model& model, const Cost& cost, const Constraints& constraints,
                const Bounds& bounds, const Normalization& norm, const double vx_zero) {
  Stage stage;
  stage.nx = NX;
  stage.nu = NU;

  if (k == 0) {
    stage.ng = 0;
    stage.ns = 0;
  } else {
    stage.ng = NPC;
    stage.ns = NS;
  }

  State xk_nz = xk;
  xk_nz.vxNonZero(vx_zero);
  stage.cost_mat = norm.normalizeCost(cost.getCost(track, xk_nz, k));
  stage.constraints_mat = norm.normalizeConstraints(constraints.getConstraints(track, xk_nz));

  stage.lin_model = norm.normalizeDynamics(model.getLinModel(xk_nz, uk));

  stage.l_bounds_x = norm.TxInv() * bounds.getBoundsLX();
  stage.u_bounds_x = norm.TxInv() * bounds.getBoundsUX();
  stage.l_bounds_u = norm.TuInv() * bounds.getBoundsLU();
  stage.u_bounds_u = norm.TuInv() * bounds.getBoundsUU();
  stage.l_bounds_s = norm.TslackInv() * bounds.getBoundsLS();
  stage.u_bounds_s = norm.TslackInv() * bounds.getBoundsUS();
  return stage;
}

Mpcc::Mpcc(const MpccConfig& config, std::unique_ptr<SolverInterface> solver)
    : ts_(config.solver.Ts),
      n_sqp_(config.solver.n_sqp),
      n_reset_(config.solver.n_reset),
      sqp_mixing_(config.solver.sqp_mixing),
      initial_velocity_(config.model.initial_velocity),
      vx_zero_(config.model.vx_zero),
      model_(config.model.car_l, config.solver.Ts),
      integrator_(model_),
      cost_(config.cost),
      constraints_(config.model.r_in, config.model.r_out),
      bounds_(config.bounds),
      normalization_(config.normalization),
      solver_(solver ? std::move(solver) : std::make_unique<OsqpInterface>()) {}

MpccSolveResult Mpcc::solve(const State& x0, const ArcSpline& track) {
  MpccSolveResult result;
  const double L = track.length();
  result.warm_start_regenerated = !valid_initial_guess_;
  if (!valid_initial_guess_) {
    generateNewInitialGuess(x0, track, L);
  } else {
    updateInitialGuess(x0, L);
  }
  result.warm_start = initial_guess_;

  int num_no_solves = 0;
  int status = -1;
  for (int i = 0; i < n_sqp_; ++i) {
    for (int k = 0; k <= N; k++) {
      stages_[k] = makeStage(initial_guess_[k].xk, initial_guess_[k].uk, k, track, model_, cost_,
                             constraints_, bounds_, normalization_, vx_zero_);
    }
    Horizon sol = solver_->solveMPC(stages_, normalization_.normalizeState(x0), &status);
    sol = normalization_.denormalize(sol);
    if (status != 0) {
      num_no_solves++;
    }
    if (status <= 1) {
      initial_guess_ = sqpSolutionUpdate(initial_guess_, sol);
    }
    result.last_status = status;
  }

  const int max_error = std::max(n_sqp_ - 1, 1);
  if (num_no_solves >= max_error) {
    num_non_solves_++;
  } else {
    num_non_solves_ = 0;
  }

  if (num_non_solves_ >= n_reset_) {
    valid_initial_guess_ = false;
    result.warm_start_reset = true;
  }

  result.horizon = initial_guess_;
  result.failed_qp_solves = num_no_solves;
  result.consecutive_failed_ticks = num_non_solves_;
  return result;
}

const Integrator& Mpcc::integrator() const { return integrator_; }

void Mpcc::updateInitialGuess(const State& x0, const double track_length) {
  for (int i = 1; i < N; i++) initial_guess_[i - 1] = initial_guess_[i];

  initial_guess_[0].xk = x0;
  initial_guess_[0].uk.setZero();

  initial_guess_[N - 1].xk = initial_guess_[N - 2].xk;
  initial_guess_[N - 1].uk.setZero();

  initial_guess_[N].xk = integrator_.RK4(initial_guess_[N - 1].xk, initial_guess_[N - 1].uk, ts_);
  initial_guess_[N].uk.setZero();

  unwrapInitialGuess(track_length);
}

void Mpcc::unwrapInitialGuess(const double track_length) {
  for (int i = 1; i <= N; i++) {
    if ((initial_guess_[i].xk.phi - initial_guess_[i - 1].xk.phi) < -M_PI) {
      initial_guess_[i].xk.phi += 2. * M_PI;
    }
    if ((initial_guess_[i].xk.phi - initial_guess_[i - 1].xk.phi) > M_PI) {
      initial_guess_[i].xk.phi -= 2. * M_PI;
    }

    if ((initial_guess_[i].xk.s - initial_guess_[i - 1].xk.s) > track_length / 2.) {
      initial_guess_[i].xk.s -= track_length;
    }
  }
}

void Mpcc::generateNewInitialGuess(const State& x0, const ArcSpline& track,
                                   const double track_length) {
  initial_guess_[0].xk = x0;
  initial_guess_[0].uk.setZero();

  for (int i = 1; i <= N; i++) {
    initial_guess_[i].xk.setZero();
    initial_guess_[i].uk.setZero();

    initial_guess_[i].xk.s = initial_guess_[i - 1].xk.s + ts_ * initial_velocity_;
    Eigen::Vector2d track_pos_i = track(initial_guess_[i].xk.s, 0);
    Eigen::Vector2d track_dpos_i = track(initial_guess_[i].xk.s, 1);
    initial_guess_[i].xk.X = track_pos_i(0);
    initial_guess_[i].xk.Y = track_pos_i(1);
    initial_guess_[i].xk.phi = atan2(track_dpos_i(1), track_dpos_i(0));
    initial_guess_[i].xk.v = initial_velocity_;
    initial_guess_[i].xk.vs = initial_velocity_;
  }
  unwrapInitialGuess(track_length);
  valid_initial_guess_ = true;
}

Horizon Mpcc::sqpSolutionUpdate(const Horizon& last_solution,
                                const Horizon& current_solution) const {
  // TODO use line search and merit function
  Horizon updated_solution;
  StateVector updated_x_vec;
  InputVector updated_u_vec;
  for (int i = 0; i <= N; i++) {
    updated_x_vec = sqp_mixing_ * stateToVector(current_solution[i].xk) +
                    (1.0 - sqp_mixing_) * stateToVector(last_solution[i].xk);
    updated_u_vec = sqp_mixing_ * inputToVector(current_solution[i].uk) +
                    (1.0 - sqp_mixing_) * inputToVector(last_solution[i].uk);

    updated_solution[i].xk = vectorToState(updated_x_vec);
    updated_solution[i].uk = vectorToInput(updated_u_vec);
  }

  return updated_solution;
}

}  // namespace mpcc
