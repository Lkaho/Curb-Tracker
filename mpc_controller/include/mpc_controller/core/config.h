#pragma once

#include "mpc_controller/core/types.h"

namespace mpcc {

// Typed configuration of the controller. loadMpccConfig (config_loader.h) fills
// it from config.json and the four files config.json names; the comments give
// the JSON key of every field as "field <- key".

// config.json: n_sqp <- n_sqp, n_reset <- n_reset, sqp_mixing <- sqp_mixing, Ts <- Ts.
struct SolverParams {
  int n_sqp = 0;          // SQP iterations per control cycle
  int n_reset = 0;        // consecutive failed cycles before the warm start is regenerated
  double sqp_mixing = 0;  // weight of the new QP solution in the SQP update
  double Ts = 0;          // model discretization and internal integration step [s]
};

// File named by model_path: car_l <- car_l, r_in <- R_in, r_out <- R_out,
// initial_velocity <- initial_velocity, vx_zero <- vx_zero.
struct ModelParams {
  double car_l = 0;             // wheelbase [m]
  double r_in = 0;              // corridor width to the right of the path [m]
  double r_out = 0;             // corridor width to the left of the path [m]
  double initial_velocity = 0;  // initial and warm start velocity, floor of the command [m/s]
  double vx_zero = 0;           // lower velocity of the linearization point [m/s]
};

// File named by cost_path: q_c <- qC, q_l <- qL, q_vs <- qVs, q_mu <- qMu,
// q_r <- qR, r_v <- rv, r_vs <- rVs, r_a <- ra, r_dw <- rdw, r_dVs <- rdVs,
// q_c_N_mult <- qCNmult, sc_quad_track <- sc_quad_track.
struct CostParams {
  double q_c = 0;
  double q_l = 0;
  double q_vs = 0;
  double q_mu = 0;
  double q_r = 0;
  double r_v = 0;
  double r_vs = 0;
  double r_a = 0;
  double r_dw = 0;
  double r_dVs = 0;
  double q_c_N_mult = 0;
  double sc_quad_track = 0;
};

// File named by bounds_path, vectors in si_index order:
// x_lower <- Xl, Yl, phil, sl, vl, deltal, vsl; x_upper <- Xu, Yu, phiu, su, vu, deltau, vsu;
// u_lower <- al, dDeltal, dVsl; u_upper <- au, dDeltau, dVsu.
struct BoundsParams {
  Bounds_x x_lower = Bounds_x::Zero();
  Bounds_x x_upper = Bounds_x::Zero();
  Bounds_u u_lower = Bounds_u::Zero();
  Bounds_u u_upper = Bounds_u::Zero();
};

// File named by normalization_path: diagonals of T_x and T_u in si_index order,
// x <- X, Y, phi, s, v, delta, vs; u <- a, dDelta, dVs.
struct NormalizationParams {
  StateVector x = StateVector::Zero();
  InputVector u = InputVector::Zero();
};

struct MpccConfig {
  SolverParams solver;
  ModelParams model;
  CostParams cost;
  BoundsParams bounds;
  NormalizationParams normalization;
};

}  // namespace mpcc
