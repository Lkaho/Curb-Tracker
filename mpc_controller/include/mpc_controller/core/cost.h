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
// Based on C++/Cost/cost.h of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#pragma once

#include <Eigen/Core>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/config.h"
#include "mpc_controller/core/types.h"

namespace mpcc{
// Preserved hard-coded lateral offset [m] of the contouring error, positive to
// the right of the path: the robot is driven 0.8 m to the right of the curb
// path (P1; open question Q4 in docs/REFACTOR_PLAN.md).
inline constexpr double kContouringOffset = 0.8;

struct CostMatrix{
    Q_MPC Q;
    R_MPC R;
    S_MPC S;
    q_MPC q;
    r_MPC r;
    Z_MPC Z;
    z_MPC z;
};

struct TrackPoint{
    const double x_ref;
    const double y_ref;
    const double dx_ref;
    const double dy_ref;
    const double theta_ref;
    const double dtheta_ref;
};

struct ErrorInfo{
    const Eigen::Matrix<double,1,2> error;
    const Eigen::Matrix<double,2,NX> d_error;
};

class Cost {
public:
    CostMatrix getCost(const ArcSpline &track, const State &x, int k) const;
    explicit Cost(const CostParams &cost_param);

private:
    TrackPoint getRefPoint(const ArcSpline &track,const State &x) const;
    ErrorInfo  getErrorInfo(const ArcSpline &track,const State &x) const;

    CostMatrix getContouringCost(const ArcSpline &track, const State &x,int k) const;
    CostMatrix getHeadingCost(const ArcSpline &track, const State &x) const;
    CostMatrix getInputCost() const;
    CostMatrix getSoftConstraintCost() const;

    CostParams cost_param_;
};
}
