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
// Based on C++/types.h of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#pragma once

#include <array>
#include <cmath>

#include <Eigen/Core>

namespace mpcc{

inline constexpr int NX = 7;    // state  [X, Y, phi, s, v, delta, vs]
inline constexpr int NU = 3;    // input  [a, dDelta, dVs]
inline constexpr int NPC = 1;   // polytopic (track) constraints per stage
inline constexpr int NS = 1;    // soft constraints per stage
inline constexpr int N = 30;    // horizon length
inline constexpr double INF = 1E5;

struct StateInputIndex{
    int X = 0;
    int Y = 1;
    int phi = 2;
    int s = 3;
    int v = 4;
    int delta = 5;
    int vs = 6;

    int a = 0;
    int dDelta = 1;
    int dVs = 2;

    int con_track = 0;
};

inline constexpr StateInputIndex si_index{};

struct State{
    double X = 0;
    double Y = 0;
    double phi = 0;
    double s = 0;
    double v = 0;
    double delta = 0;
    double vs = 0;

    void setZero()
    {
        X = 0.0;
        Y = 0.0;
        phi = 0.0;
        s = 0.0;
        v = 0.0;
        delta = 0.0;
        vs = 0.0;
    }

    void unwrap(double track_length)
    {
        if (phi > M_PI)
            phi -= 2.0 * M_PI;
        if (phi < -M_PI)
            phi += 2.0 * M_PI;

        if (s > track_length)
            s -= track_length;
        if (s < 0)
            s += track_length;
    }

    void vxNonZero(double vx_zero)
    {
        if(v < vx_zero){
            v = vx_zero;
            delta = 0.0;
        }
    }

};

struct Input{
    double a = 0;
    double dDelta = 0;
    double dVs = 0;

    void setZero()
    {
        a = 0.0;
        dDelta = 0.0;
        dVs = 0.0;
    }
};

struct OptVariables {
    State xk;
    Input uk;
};

using Horizon = std::array<OptVariables, N + 1>;

typedef Eigen::Matrix<double,NX,1> StateVector;
typedef Eigen::Matrix<double,NU,1> InputVector;

typedef Eigen::Matrix<double,NX,NX> A_MPC;
typedef Eigen::Matrix<double,NX,NU> B_MPC;
typedef Eigen::Matrix<double,NX,1> g_MPC;

typedef Eigen::Matrix<double,NX,NX> Q_MPC;
typedef Eigen::Matrix<double,NU,NU> R_MPC;
typedef Eigen::Matrix<double,NX,NU> S_MPC;

typedef Eigen::Matrix<double,NX,1> q_MPC;
typedef Eigen::Matrix<double,NU,1> r_MPC;

typedef Eigen::Matrix<double,NPC,NX> C_MPC;
typedef Eigen::Matrix<double,1,NX> C_i_MPC;
typedef Eigen::Matrix<double,NPC,NU> D_MPC;
typedef Eigen::Matrix<double,NPC,1> d_MPC;

typedef Eigen::Matrix<double,NS,NS> Z_MPC;
typedef Eigen::Matrix<double,NS,1> z_MPC;

typedef Eigen::Matrix<double,NX,NX> TX_MPC;
typedef Eigen::Matrix<double,NU,NU> TU_MPC;
typedef Eigen::Matrix<double,NS,NS> TS_MPC;

typedef Eigen::Matrix<double,NX,1> Bounds_x;
typedef Eigen::Matrix<double,NU,1> Bounds_u;
typedef Eigen::Matrix<double,NS,1> Bounds_s;

StateVector stateToVector(const State &x);
InputVector inputToVector(const Input &u);

State vectorToState(const StateVector &xk);
Input vectorToInput(const InputVector &uk);

State arrayToState(const double *xk);
Input arrayToInput(const double *uk);
}
