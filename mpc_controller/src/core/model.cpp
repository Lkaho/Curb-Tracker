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
// Based on C++/Model/model.cpp of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#include "mpc_controller/core/model.h"

#include <cmath>

namespace mpcc{
Model::Model(double car_l, double Ts)
:car_l_(car_l),ts_(Ts)
{
}

StateVector Model::getF(const State &x,const Input &u) const
{
    const double phi = x.phi;
    const double v = x.v;
    const double delta = x.delta;
    const double vs = x.vs;
    const double car_l = car_l_;

    const double a = u.a;
    const double dDelta = u.dDelta;
    const double dVs = u.dVs;

    StateVector f;
    f(0) = v * std::cos(phi);
    f(1) = v * std::sin(phi);
    f(2) = v / car_l * std::tan(delta);
    f(3) = vs;
    f(4) = a;
    f(5) = dDelta;
    f(6) = dVs;
    
    return f;
}

LinModelMatrix Model::getModelJacobian(const State &x, const Input &u) const
{
    // compute jacobian of the model
    // state values
    const double phi = x.phi;
    const double delta = x.delta;
    const double v = x.v;
    const double car_l = car_l_;

    A_MPC A_c = A_MPC::Zero();
    B_MPC B_c = B_MPC::Zero();
    g_MPC g_c = g_MPC::Zero();

    const StateVector f = getF(x,u);

    // compute jacobian of the model
   A_c(0, 2) = -v * std::sin(phi);
   A_c(0, 4) = std::cos(phi);
   A_c(1, 2) = v * std::cos(phi);
   A_c(1, 4) = std::sin(phi);
   A_c(2, 4) = std::tan(delta) / car_l;
   A_c(2, 5) = v * (std::pow(std::tan(delta), 2) + 1) / car_l;
   A_c(3, 6) = 1.0;

   B_c(4, 0) = 1.0;
   B_c(5, 1) = 1.0;
   B_c(6, 2) = 1.0;

    //zero order term
    g_c = f - A_c*stateToVector(x) - B_c*inputToVector(u);

    return {A_c,B_c,g_c};
}

// Third-order Taylor expansion of the matrix exponential (ZOH) of Ts*[A,B,g;0].
LinModelMatrix Model::discretizeModel(const LinModelMatrix &lin_model_c) const
{
   // disctetize the continuous time linear model \dot x = A x + B u + g using ZHO
   Eigen::Matrix<double,NX+NU+1,NX+NU+1> temp = Eigen::Matrix<double,NX+NU+1,NX+NU+1>::Zero();
   // building matrix necessary for expm
   // temp = Ts*[A,B,g;zeros]
   temp.block<NX,NX>(0,0) = lin_model_c.A;
   temp.block<NX,NU>(0,NX) = lin_model_c.B;
   temp.block<NX,1>(0,NX+NU) = lin_model_c.g;
   temp = temp*ts_;
   Eigen::Matrix<double,NX+NU+1,NX+NU+1> eye;
   eye.setIdentity();
   const Eigen::Matrix<double,NX+NU+1,NX+NU+1> temp_mult = temp * temp;

   const Eigen::Matrix<double,NX+NU+1,NX+NU+1> temp_res = eye + temp + 1./2.0 * temp_mult + 1./6.0 * temp_mult * temp;

   // x_{k+1} = Ad x_k + Bd u_k + gd
   const A_MPC A_d = temp_res.block<NX,NX>(0,0);
   const B_MPC B_d = temp_res.block<NX,NU>(0,NX);
   const g_MPC g_d = temp_res.block<NX,1>(0,NX+NU);

   return {A_d,B_d,g_d};
}


LinModelMatrix Model::getLinModel(const State &x, const Input &u) const
{
    // compute linearized and discretized model
    const LinModelMatrix lin_model_c = getModelJacobian(x,u);
    // discretize the system
    return discretizeModel(lin_model_c);
}
}
