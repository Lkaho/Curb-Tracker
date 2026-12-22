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
