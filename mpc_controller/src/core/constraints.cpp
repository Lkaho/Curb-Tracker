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
// Based on C++/Constraints/constraints.cpp of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#include "mpc_controller/core/constraints.h"

#include <Eigen/Core>

namespace mpcc{
Constraints::Constraints(double r_in, double r_out)
:r_in_(r_in),r_out_(r_out)
{
}

OneDConstraint Constraints::getTrackConstraints(const ArcSpline &track,
                                                const State &x) const
{
    // given arc length s and the track -> compute linearized track constraints
    const double s = x.s;

    // X-Y point of the center line
    const Eigen::Vector2d pos_center = track(s, 0);
    const Eigen::Vector2d d_center   = track(s, 1);
    // Tangent of center line at s
    const Eigen::Vector2d tan_center = {-d_center(1),d_center(0)};

    // inner and outer track boundary given left and right width of track
    // TODO make R_out and R_in dependent on s
    const Eigen::Vector2d pos_outer = pos_center + r_out_*tan_center;
    const Eigen::Vector2d pos_inner = pos_center - r_in_*tan_center;

    // Define track Jacobian as Perpendicular vector
    C_i_MPC C_track_constraint = C_i_MPC::Zero();
    C_track_constraint(0,0) = tan_center(0);
    C_track_constraint(0,1) = tan_center(1);
    // Compute bounds
    const double track_constraint_lower = tan_center(0)*pos_inner(0) + tan_center(1)*pos_inner(1);
    const double track_constraint_upper = tan_center(0)*pos_outer(0) + tan_center(1)*pos_outer(1);

    return {C_track_constraint,track_constraint_lower,track_constraint_upper};
}


ConstraintsMatrix Constraints::getConstraints(const ArcSpline &track,
                                              const State &x) const
{
    // compute all the polytopic state constraints
    // compute the track constraints

    const OneDConstraint track_constraints = getTrackConstraints(track, x);

    C_MPC C_constraints_matrix;
    d_MPC dl_constraints_matrix;
    d_MPC du_constraints_matrix;

    C_constraints_matrix.row(si_index.con_track) = track_constraints.C_i;
    dl_constraints_matrix(si_index.con_track) = track_constraints.dl_i;
    du_constraints_matrix(si_index.con_track) = track_constraints.du_i;


    return {C_constraints_matrix,D_MPC::Zero(),dl_constraints_matrix,du_constraints_matrix};
}
}
