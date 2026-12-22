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
// Based on C++/MPC/mpc.h of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#pragma once

#include <array>
#include <memory>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/bounds.h"
#include "mpc_controller/core/config.h"
#include "mpc_controller/core/constraints.h"
#include "mpc_controller/core/cost.h"
#include "mpc_controller/core/integrator.h"
#include "mpc_controller/core/model.h"
#include "mpc_controller/core/normalization.h"
#include "mpc_controller/core/solver_interface.h"
#include "mpc_controller/core/stage.h"
#include "mpc_controller/core/types.h"

namespace mpcc {

// Normalized QP stage k, linearized around (xk, uk) after xk.vxNonZero(vx_zero)
// (P8). Stage 0 has no polytopic and no soft constraints; stages 1..N have NPC
// polytopic constraints, softened with NS slacks (P15).
Stage makeStage(const State& xk, const Input& uk, int k, const ArcSpline& track,
                const Model& model, const Cost& cost, const Constraints& constraints,
                const Bounds& bounds, const Normalization& norm, double vx_zero);

// Outcome of one Mpcc::solve call; all horizons are denormalized.
struct MpccSolveResult {
  Horizon warm_start;                // initial guess before the SQP iterations (project_state marker)
  Horizon horizon;                   // initial guess after the SQP iterations
  int last_status = -1;              // solver status of the last QP (0 = success)
  int failed_qp_solves = 0;          // QPs with status != 0 in this call
  int consecutive_failed_ticks = 0;  // consecutive calls with at least max(n_sqp - 1, 1) failed QPs
  bool warm_start_regenerated = false;  // the warm start was generated from the path in this call
  bool warm_start_reset = false;        // n_reset reached: the next call regenerates the warm start
};

// Sequential quadratic programming loop of the MPCC: warm start handling,
// QP setup, solver calls and the SQP update.
class Mpcc {
 public:
  // solver == nullptr selects OsqpInterface.
  explicit Mpcc(const MpccConfig& config, std::unique_ptr<SolverInterface> solver = nullptr);

  // One control cycle for the measured state x0 on track.
  //
  // Precondition: x0.s is already the projection of (x0.X, x0.Y) on track and
  // unwrapped with State::unwrap(track.length()).
  //
  // The first call, and the first call after a warm start reset, generates the
  // warm start from the path (P26); otherwise the previous horizon is shifted
  // by one stage (P5). Then n_sqp QPs are solved; every solution with status
  // <= 1 is mixed into the current guess, guess = m * solution + (1 - m) * guess
  // with m = sqp_mixing (P12). A call with at least max(n_sqp - 1, 1) failed QPs
  // counts as failed; after n_reset consecutive failed calls the warm start is
  // reset. The counter is not cleared by the reset, so every further failed
  // call resets again until a call succeeds (P12).
  MpccSolveResult solve(const State& x0, const ArcSpline& track);

  const Integrator& integrator() const;

 private:
  void generateNewInitialGuess(const State& x0, const ArcSpline& track, double track_length);
  void updateInitialGuess(const State& x0, double track_length);
  void unwrapInitialGuess(double track_length);
  Horizon sqpSolutionUpdate(const Horizon& last_solution, const Horizon& current_solution) const;

  double ts_;
  int n_sqp_;
  int n_reset_;
  double sqp_mixing_;
  double initial_velocity_;
  double vx_zero_;

  Model model_;
  Integrator integrator_;
  Cost cost_;
  Constraints constraints_;
  Bounds bounds_;
  Normalization normalization_;
  std::unique_ptr<SolverInterface> solver_;

  std::array<Stage, N + 1> stages_;
  Horizon initial_guess_;
  bool valid_initial_guess_ = false;
  int num_non_solves_ = 0;
};

}  // namespace mpcc
