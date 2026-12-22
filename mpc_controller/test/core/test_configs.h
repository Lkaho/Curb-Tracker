#pragma once

#include <gtest/gtest.h>

#include "mpc_controller/core/config.h"
#include "mpc_controller/core/types.h"

namespace mpcc_test {

/// Configuration "gcfg" of REFACTOR_PLAN.md Appendix C (closed-loop golden data
/// G1): the Appendix B model and cost values and a deliberately non-identity
/// normalization.
inline mpcc::MpccConfig goldenConfig() {
  mpcc::MpccConfig config;
  config.solver.n_sqp = 2;
  config.solver.n_reset = 5;
  config.solver.sqp_mixing = 0.8;
  config.solver.Ts = 0.05;

  config.model.car_l = 0.98;
  config.model.r_in = 1.5;
  config.model.r_out = 0.0;
  config.model.initial_velocity = 0.3;
  config.model.vx_zero = 0.1;

  config.cost.q_c = 10;
  config.cost.q_l = 100;
  config.cost.q_vs = 1;
  config.cost.q_mu = 0.1;
  config.cost.q_r = 0.1;
  config.cost.r_v = 0.1;
  config.cost.r_vs = 0.1;
  config.cost.r_a = 0.1;
  config.cost.r_dw = 1;
  config.cost.r_dVs = 0.1;
  config.cost.q_c_N_mult = 10;
  config.cost.sc_quad_track = 100;

  config.bounds.x_lower(mpcc::si_index.X) = -1e5;
  config.bounds.x_upper(mpcc::si_index.X) = 1e5;
  config.bounds.x_lower(mpcc::si_index.Y) = -1e5;
  config.bounds.x_upper(mpcc::si_index.Y) = 1e5;
  config.bounds.x_lower(mpcc::si_index.phi) = -1e5;
  config.bounds.x_upper(mpcc::si_index.phi) = 1e5;
  config.bounds.x_lower(mpcc::si_index.s) = -1e5;
  config.bounds.x_upper(mpcc::si_index.s) = 1e5;
  config.bounds.x_lower(mpcc::si_index.v) = 0;
  config.bounds.x_upper(mpcc::si_index.v) = 1.0;
  config.bounds.x_lower(mpcc::si_index.delta) = -0.6;
  config.bounds.x_upper(mpcc::si_index.delta) = 0.6;
  config.bounds.x_lower(mpcc::si_index.vs) = 0;
  config.bounds.x_upper(mpcc::si_index.vs) = 1.0;
  config.bounds.u_lower(mpcc::si_index.a) = -1;
  config.bounds.u_upper(mpcc::si_index.a) = 1;
  config.bounds.u_lower(mpcc::si_index.dDelta) = -1;
  config.bounds.u_upper(mpcc::si_index.dDelta) = 1;
  config.bounds.u_lower(mpcc::si_index.dVs) = -2;
  config.bounds.u_upper(mpcc::si_index.dVs) = 2;

  config.normalization.x(mpcc::si_index.X) = 2;
  config.normalization.x(mpcc::si_index.Y) = 2;
  config.normalization.x(mpcc::si_index.phi) = 1;
  config.normalization.x(mpcc::si_index.s) = 4;
  config.normalization.x(mpcc::si_index.v) = 1;
  config.normalization.x(mpcc::si_index.delta) = 0.5;
  config.normalization.x(mpcc::si_index.vs) = 1;
  config.normalization.u(mpcc::si_index.a) = 1;
  config.normalization.u(mpcc::si_index.dDelta) = 0.5;
  config.normalization.u(mpcc::si_index.dVs) = 1;
  return config;
}

/// Values of the shipped config/example/*.json files, written out on purpose
/// (not derived from another helper) so that this function pins those files.
inline mpcc::MpccConfig exampleConfig() {
  mpcc::MpccConfig config;
  config.solver.n_sqp = 2;
  config.solver.n_reset = 5;
  config.solver.sqp_mixing = 0.8;
  config.solver.Ts = 0.05;

  config.model.car_l = 0.98;
  config.model.r_in = 1.5;
  config.model.r_out = 0.0;
  config.model.initial_velocity = 0.3;
  config.model.vx_zero = 0.1;

  config.cost.q_c = 10;
  config.cost.q_l = 100;
  config.cost.q_vs = 1;
  config.cost.q_mu = 0.1;
  config.cost.q_r = 0.1;
  config.cost.r_v = 0.1;
  config.cost.r_vs = 0.1;
  config.cost.r_a = 0.1;
  config.cost.r_dw = 1;
  config.cost.r_dVs = 0.1;
  config.cost.q_c_N_mult = 10;
  config.cost.sc_quad_track = 100;

  config.bounds.x_lower(mpcc::si_index.X) = -1e5;
  config.bounds.x_upper(mpcc::si_index.X) = 1e5;
  config.bounds.x_lower(mpcc::si_index.Y) = -1e5;
  config.bounds.x_upper(mpcc::si_index.Y) = 1e5;
  config.bounds.x_lower(mpcc::si_index.phi) = -1e5;
  config.bounds.x_upper(mpcc::si_index.phi) = 1e5;
  config.bounds.x_lower(mpcc::si_index.s) = -1e5;
  config.bounds.x_upper(mpcc::si_index.s) = 1e5;
  config.bounds.x_lower(mpcc::si_index.v) = 0;
  config.bounds.x_upper(mpcc::si_index.v) = 1.0;
  config.bounds.x_lower(mpcc::si_index.delta) = -0.6;
  config.bounds.x_upper(mpcc::si_index.delta) = 0.6;
  config.bounds.x_lower(mpcc::si_index.vs) = 0;
  config.bounds.x_upper(mpcc::si_index.vs) = 1.0;
  config.bounds.u_lower(mpcc::si_index.a) = -1;
  config.bounds.u_upper(mpcc::si_index.a) = 1;
  config.bounds.u_lower(mpcc::si_index.dDelta) = -1;
  config.bounds.u_upper(mpcc::si_index.dDelta) = 1;
  config.bounds.u_lower(mpcc::si_index.dVs) = -2;
  config.bounds.u_upper(mpcc::si_index.dVs) = 2;

  config.normalization.x(mpcc::si_index.X) = 1;
  config.normalization.x(mpcc::si_index.Y) = 1;
  config.normalization.x(mpcc::si_index.phi) = 1;
  config.normalization.x(mpcc::si_index.s) = 1;
  config.normalization.x(mpcc::si_index.v) = 1;
  config.normalization.x(mpcc::si_index.delta) = 1;
  config.normalization.x(mpcc::si_index.vs) = 1;
  config.normalization.u(mpcc::si_index.a) = 1;
  config.normalization.u(mpcc::si_index.dDelta) = 1;
  config.normalization.u(mpcc::si_index.dVs) = 1;
  return config;
}

/// goldenConfig() with identity normalization: the configuration of the
/// Appendix B unit golden values.
inline mpcc::MpccConfig unitTestConfig() {
  mpcc::MpccConfig config = goldenConfig();
  config.normalization.x = mpcc::StateVector::Ones();
  config.normalization.u = mpcc::InputVector::Ones();
  return config;
}

/// Expects every field of @p actual to equal (exactly) the one of @p expected.
inline void expectConfigEq(const mpcc::MpccConfig& actual, const mpcc::MpccConfig& expected) {
  EXPECT_EQ(actual.solver.n_sqp, expected.solver.n_sqp) << "solver.n_sqp";
  EXPECT_EQ(actual.solver.n_reset, expected.solver.n_reset) << "solver.n_reset";
  EXPECT_EQ(actual.solver.sqp_mixing, expected.solver.sqp_mixing) << "solver.sqp_mixing";
  EXPECT_EQ(actual.solver.Ts, expected.solver.Ts) << "solver.Ts";

  EXPECT_EQ(actual.model.car_l, expected.model.car_l) << "model.car_l";
  EXPECT_EQ(actual.model.r_in, expected.model.r_in) << "model.r_in";
  EXPECT_EQ(actual.model.r_out, expected.model.r_out) << "model.r_out";
  EXPECT_EQ(actual.model.initial_velocity, expected.model.initial_velocity)
      << "model.initial_velocity";
  EXPECT_EQ(actual.model.vx_zero, expected.model.vx_zero) << "model.vx_zero";

  EXPECT_EQ(actual.cost.q_c, expected.cost.q_c) << "cost.q_c";
  EXPECT_EQ(actual.cost.q_l, expected.cost.q_l) << "cost.q_l";
  EXPECT_EQ(actual.cost.q_vs, expected.cost.q_vs) << "cost.q_vs";
  EXPECT_EQ(actual.cost.q_mu, expected.cost.q_mu) << "cost.q_mu";
  EXPECT_EQ(actual.cost.q_r, expected.cost.q_r) << "cost.q_r";
  EXPECT_EQ(actual.cost.r_v, expected.cost.r_v) << "cost.r_v";
  EXPECT_EQ(actual.cost.r_vs, expected.cost.r_vs) << "cost.r_vs";
  EXPECT_EQ(actual.cost.r_a, expected.cost.r_a) << "cost.r_a";
  EXPECT_EQ(actual.cost.r_dw, expected.cost.r_dw) << "cost.r_dw";
  EXPECT_EQ(actual.cost.r_dVs, expected.cost.r_dVs) << "cost.r_dVs";
  EXPECT_EQ(actual.cost.q_c_N_mult, expected.cost.q_c_N_mult) << "cost.q_c_N_mult";
  EXPECT_EQ(actual.cost.sc_quad_track, expected.cost.sc_quad_track) << "cost.sc_quad_track";

  for (int i = 0; i < mpcc::NX; ++i) {
    EXPECT_EQ(actual.bounds.x_lower(i), expected.bounds.x_lower(i)) << "bounds.x_lower(" << i << ")";
    EXPECT_EQ(actual.bounds.x_upper(i), expected.bounds.x_upper(i)) << "bounds.x_upper(" << i << ")";
    EXPECT_EQ(actual.normalization.x(i), expected.normalization.x(i))
        << "normalization.x(" << i << ")";
  }
  for (int i = 0; i < mpcc::NU; ++i) {
    EXPECT_EQ(actual.bounds.u_lower(i), expected.bounds.u_lower(i)) << "bounds.u_lower(" << i << ")";
    EXPECT_EQ(actual.bounds.u_upper(i), expected.bounds.u_upper(i)) << "bounds.u_upper(" << i << ")";
    EXPECT_EQ(actual.normalization.u(i), expected.normalization.u(i))
        << "normalization.u(" << i << ")";
  }
}

}  // namespace mpcc_test
