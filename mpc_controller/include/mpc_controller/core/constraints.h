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
// Based on C++/Constraints/constraints.h of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#pragma once

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/types.h"

namespace mpcc{
struct ConstraintsMatrix {
    // dl <= C xk + D uk <= du
    C_MPC C;    //polytopic state constraints
    D_MPC D;    //polytopic input constraints
    d_MPC dl;   //lower bounds
    d_MPC du;   //upper bounds
};

struct OneDConstraint {
    const C_i_MPC C_i;
    const double dl_i;
    const double du_i;
};

class Constraints {
public:
    ConstraintsMatrix getConstraints(const ArcSpline &track,
                                     const State &x) const;

    Constraints(double r_in, double r_out);
private:
    OneDConstraint getTrackConstraints(const ArcSpline &track,
                                       const State &x) const;

    double r_in_;
    double r_out_;
};
}
