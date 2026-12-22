#pragma once

#include "mpc_controller/core/constraints.h"
#include "mpc_controller/core/cost.h"
#include "mpc_controller/core/model.h"
#include "mpc_controller/core/types.h"

namespace mpcc {

// One stage k = 0..N of the QP handed to SolverInterface::solveMPC (built by
// makeStage, in normalized coordinates).
struct Stage {
  LinModelMatrix lin_model;           // x_{k+1} = A x_k + B u_k + g
  CostMatrix cost_mat;                // stage cost and soft constraint cost
  ConstraintsMatrix constraints_mat;  // dl <= C x_k + D u_k <= du

  Bounds_x u_bounds_x;
  Bounds_x l_bounds_x;

  Bounds_u u_bounds_u;
  Bounds_u l_bounds_u;

  Bounds_s u_bounds_s;
  Bounds_s l_bounds_s;

  // nx  -> number of states
  // nu  -> number of inputs
  // nbx -> number of bounds on x
  // nbu -> number of bounds on u
  // ng  -> number of polytopic constraints
  // ns  -> number of soft constraints
  int nx = 0, nu = 0, nbx = 0, nbu = 0, ng = 0, ns = 0;
};

}  // namespace mpcc
