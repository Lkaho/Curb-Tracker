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
// Based on C++/MPC/mpc.cpp of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#include "mpc_controller/core/normalization.h"

namespace mpcc {

Normalization::Normalization(const NormalizationParams& param) {
  tx_.setIdentity();
  for (int i = 0; i < NX; i++) {
    tx_(i, i) = param.x(i);
  }
  tx_inv_.setIdentity();
  for (int i = 0; i < NX; i++) {
    tx_inv_(i, i) = 1.0 / tx_(i, i);
  }

  tu_.setIdentity();
  for (int i = 0; i < NU; i++) {
    tu_(i, i) = param.u(i);
  }
  tu_inv_.setIdentity();
  for (int i = 0; i < NU; i++) {
    tu_inv_(i, i) = 1.0 / tu_(i, i);
  }

  t_slack_.setIdentity();
  t_slack_inv_.setIdentity();
}

CostMatrix Normalization::normalizeCost(const CostMatrix& cost_mat) const {
  const Q_MPC Q = tx_ * cost_mat.Q * tx_;
  const R_MPC R = tu_ * cost_mat.R * tu_;
  const q_MPC q = tx_ * cost_mat.q;
  const r_MPC r = tu_ * cost_mat.r;
  const Z_MPC Z = t_slack_ * cost_mat.Z * t_slack_;
  const z_MPC z = t_slack_ * cost_mat.z;
  return {Q, R, S_MPC::Zero(), q, r, Z, z};
}

LinModelMatrix Normalization::normalizeDynamics(const LinModelMatrix& lin_model) const {
  const A_MPC A = tx_inv_ * lin_model.A * tx_;
  const B_MPC B = tx_inv_ * lin_model.B * tu_;
  const g_MPC g = tx_inv_ * lin_model.g;
  return {A, B, g};
}

ConstraintsMatrix Normalization::normalizeConstraints(const ConstraintsMatrix& con_mat) const {
  const C_MPC C = con_mat.C * tx_;
  const D_MPC D = con_mat.D * tu_;
  const d_MPC dl = con_mat.dl;
  const d_MPC du = con_mat.du;
  return {C, D, dl, du};
}

State Normalization::normalizeState(const State& x) const {
  return vectorToState(tx_inv_ * stateToVector(x));
}

Horizon Normalization::denormalize(const Horizon& solution) const {
  Horizon denormalized_solution;
  StateVector updated_x_vec;
  InputVector updated_u_vec;
  for (int i = 0; i <= N; i++) {
    updated_x_vec = tx_ * stateToVector(solution[i].xk);
    updated_u_vec = tu_ * inputToVector(solution[i].uk);

    denormalized_solution[i].xk = vectorToState(updated_x_vec);
    denormalized_solution[i].uk = vectorToInput(updated_u_vec);
  }
  return denormalized_solution;
}

const TX_MPC& Normalization::Tx() const { return tx_; }

const TX_MPC& Normalization::TxInv() const { return tx_inv_; }

const TU_MPC& Normalization::Tu() const { return tu_; }

const TU_MPC& Normalization::TuInv() const { return tu_inv_; }

const TS_MPC& Normalization::Tslack() const { return t_slack_; }

const TS_MPC& Normalization::TslackInv() const { return t_slack_inv_; }

}  // namespace mpcc
