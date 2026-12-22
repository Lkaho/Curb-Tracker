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
// Based on C++/Interfaces/solver_interface.h of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#pragma once

#include <array>

#include "mpc_controller/core/stage.h"
#include "mpc_controller/core/types.h"

namespace mpcc{
// QP solver used by Mpcc.
//
// solveMPC solves the QP described by the N + 1 stages for the initial state
// x0. The stages and x0 are in normalized coordinates (see Normalization), and
// so is the returned horizon. *status is always set: 0 means success, 1 that
// the iteration limit was reached with a solution that is still usable, and 2 or
// more that there is no solution (Mpcc keeps its previous guess). The returned
// [0].xk equals x0.
class SolverInterface {
public:
    virtual ~SolverInterface() = default;
    virtual Horizon solveMPC(std::array<Stage,N+1> &stages,const State &x0,int *status) = 0;
};
}
