#pragma once

#include "mpc_controller/core/config.h"
#include "mpc_controller/core/constraints.h"
#include "mpc_controller/core/cost.h"
#include "mpc_controller/core/model.h"
#include "mpc_controller/core/types.h"

namespace mpcc {

// Diagonal scaling of the QP: the solver works on x_n = T_x^-1 x, u_n = T_u^-1 u
// and s_n = T_s^-1 s; denormalize() maps its solution back.
class Normalization {
 public:
  // T_x and T_u are diagonal with the factors of param; T_s is the identity.
  explicit Normalization(const NormalizationParams& param);

  CostMatrix normalizeCost(const CostMatrix& cost_mat) const;
  LinModelMatrix normalizeDynamics(const LinModelMatrix& lin_model) const;
  ConstraintsMatrix normalizeConstraints(const ConstraintsMatrix& con_mat) const;
  State normalizeState(const State& x) const;
  Horizon denormalize(const Horizon& solution) const;

  const TX_MPC& Tx() const;
  const TX_MPC& TxInv() const;
  const TU_MPC& Tu() const;
  const TU_MPC& TuInv() const;
  const TS_MPC& Tslack() const;
  const TS_MPC& TslackInv() const;

 private:
  TX_MPC tx_;
  TX_MPC tx_inv_;
  TU_MPC tu_;
  TU_MPC tu_inv_;
  TS_MPC t_slack_;
  TS_MPC t_slack_inv_;
};

}  // namespace mpcc
