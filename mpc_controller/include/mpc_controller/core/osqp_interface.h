#pragma once

#include <array>
#include <memory>

#include "mpc_controller/core/solver_interface.h"
#include "mpc_controller/core/stage.h"
#include "mpc_controller/core/types.h"

namespace mpcc {

// SolverInterface implemented with OSQP: the stages are stacked into one sparse
// QP over all inputs, states and slacks.
//
// The solver keeps its workspace between the calls: every QP starts from the
// solution of the previous one, and only the values of the matrices are
// updated. A QP that fails discards the workspace, so that it cannot affect the
// next one.
//
// The stages must have the layout of makeStage: no track constraint at stage 0
// and one soft track constraint at the stages 1..N. A pair of bounds is ignored
// unless both sides are finite, -INF < l and u < INF.
//
// *status: 0 solved to the tolerance; 1 iteration limit reached, but solved to
// ten times the tolerance; 2 no solution, only [0].xk of the horizon is set.
class OsqpInterface final : public SolverInterface {
 public:
  OsqpInterface();
  ~OsqpInterface() override;

  Horizon solveMPC(std::array<Stage, N + 1>& stages, const State& x0, int* status) override;

 private:
  struct Impl;  // keeps the headers of OSQP out of this one
  std::unique_ptr<Impl> impl_;
};

}  // namespace mpcc
