// Tests of mpcc::Cost, mpcc::Constraints and mpcc::Normalization:
// characterization ("golden") values of the original classes
// (docs/REFACTOR_PLAN.md, Appendix B; tolerance |a - b| <= 1e-9 * max(1, |b|)),
// the intent of the former src/Tests checks (REFACTOR_PLAN.md section 7.2:
// track corridor and contouring cost on a unit circle) and the silence of the
// core constructors and of the configuration loader (L1a).

#include <cmath>
#include <string>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/bounds.h"
#include "mpc_controller/core/config.h"
#include "mpc_controller/core/config_loader.h"
#include "mpc_controller/core/constraints.h"
#include "mpc_controller/core/cost.h"
#include "mpc_controller/core/integrator.h"
#include "mpc_controller/core/model.h"
#include "mpc_controller/core/normalization.h"
#include "mpc_controller/core/types.h"

#include "test_configs.h"
#include "test_utils.h"

namespace {

using mpcc_test::expectNearRel;
using mpcc_test::matrixFromRows;

constexpr double kTs = 0.05;

// States of Appendix B.
mpcc::State stateA() { return {0.3, -0.7, 0.2, 1.1, 0.8, 0.15, 0.75}; }
mpcc::State stateB() { return {2.0, -0.2, -0.1, 3.0, 0.05, 0.0, 0.9}; }
// The input ub = 0 of docs/REFACTOR_PLAN.md Appendix B is no longer an argument of getCost/getConstraints.

/// Fits the Appendix B track.
class CostConstraintsGolden : public ::testing::Test {
 protected:
  void SetUp() override {
    const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
    ASSERT_TRUE(track_.setWayPoints(waypoints.x, waypoints.y));
  }

  mpcc::ArcSpline track_;
};

/// Cost terms that are identical in all four cases of Appendix B.
void expectConstantCostTerms(const mpcc::CostMatrix& cost, const std::string& label) {
  expectNearRel(cost.R, matrixFromRows(3, 3, {0.2, 0, 0, 0, 2, 0, 0, 0, 0.2}), label + ".R");
  expectNearRel(cost.r, matrixFromRows(3, 1, {0, 0, 0}), label + ".r");
  expectNearRel(cost.Z, matrixFromRows(1, 1, {100}), label + ".Z");
  expectNearRel(cost.z, matrixFromRows(1, 1, {1}), label + ".z");
}

/// Cost::getCost on the state after vxNonZero(0.1), as the golden generator does.
mpcc::CostMatrix costAt(const mpcc::Cost& cost, const mpcc::ArcSpline& track, mpcc::State x, int k) {
  x.vxNonZero(0.1);
  return cost.getCost(track, x, k);
}

TEST_F(CostConstraintsGolden, CostStateAFirstStage) {
  const mpcc::Cost cost(mpcc_test::unitTestConfig().cost);
  const mpcc::CostMatrix matrices = costAt(cost, track_, stateA(), 1);
  const Eigen::MatrixXd expected_q_matrix = matrixFromRows(7, 7, {
      196.32112485991752, 25.468871253326732, 0, -199.60319195245739, 0, 0, 0,
      25.468871253326732, 23.6788751400825, 0, -29.09570324674845, 0, 0, 0,
      0, 0, 0.20000000000000001, 0, 0, 0, 0,
      -199.60319195245739, -29.09570324674845, 0, 203.44303923195449, 0, 0, 0,
      0, 0, 0, 0, 0.20000000000000001, 0, 0,
      0, 0, 0, 0, 0, 0.20000000000000001, 0,
      0, 0, 0, 0, 0, 0, 0.20000000000000001});
  expectNearRel(matrices.Q, expected_q_matrix, "cost[xa,k=1].Q");
  const Eigen::MatrixXd expected_q_vector = matrixFromRows(7, 1, {
      399.35290399474121, 74.208468488602179, -0.028690746359812298, -409.54847506719318, 0, 0, -1});
  expectNearRel(matrices.q, expected_q_vector, "cost[xa,k=1].q");
  expectConstantCostTerms(matrices, "cost[xa,k=1]");
}

TEST_F(CostConstraintsGolden, CostStateBFirstStage) {
  const mpcc::Cost cost(mpcc_test::unitTestConfig().cost);
  const mpcc::CostMatrix matrices = costAt(cost, track_, stateB(), 1);
  const Eigen::MatrixXd expected_q_matrix = matrixFromRows(7, 7, {
      196.35828939126125, 25.342569984419015, 0, -196.79553135712266, 0, 0, 0,
      25.342569984419015, 23.641710608738755, 0, -28.033762197502654, 0, 0, 0,
      0, 0, 0.20000000000000001, 0, 0, 0, 0,
      -196.79553135712266, -28.033762197502654, 0, 197.57452494310041, 0, 0, 0,
      0, 0, 0, 0, 0.20000000000000001, 0, 0,
      0, 0, 0, 0, 0, 0.20000000000000001, 0,
      0, 0, 0, 0, 0, 0, 0.20000000000000001});
  expectNearRel(matrices.Q, expected_q_matrix, "cost[xb,k=1].Q");
  const Eigen::MatrixXd expected_q_vector = matrixFromRows(7, 1, {
      394.09479921724687, 71.977300865219902, -0.028544462279648242, -397.7032580759693, 0, 0, -1});
  expectNearRel(matrices.q, expected_q_vector, "cost[xb,k=1].q");
  expectConstantCostTerms(matrices, "cost[xb,k=1]");
}

TEST_F(CostConstraintsGolden, CostStateATerminalStage) {
  const mpcc::Cost cost(mpcc_test::unitTestConfig().cost);
  const mpcc::CostMatrix matrices = costAt(cost, track_, stateA(), mpcc::N);
  const Eigen::MatrixXd expected_q_matrix = matrixFromRows(7, 7, {
      200, 0, 0, -199.26721698938607, 0, 0, 0,
      0, 200, 0, -31.421659620090459, 0, 0, 0,
      0, 0, 0.20000000000000001, 0, 0, 0, 0,
      -199.26721698938607, -31.421659620090459, 0, 203.47372229987951, 0, 0, 0,
      0, 0, 0, 0, 0.20000000000000001, 0, 0,
      0, 0, 0, 0, 0, 0.20000000000000001, 0,
      0, 0, 0, 0, 0, 0, 0.20000000000000001});
  expectNearRel(matrices.Q, expected_q_matrix, "cost[xa,k=N].Q");
  const Eigen::MatrixXd expected_q_vector = matrixFromRows(7, 1, {
      378.31108103390341, 219.88111556649528, -0.028690746359812298, -411.47012922044121, 0, 0, -1});
  expectNearRel(matrices.q, expected_q_vector, "cost[xa,k=N].q");
  expectConstantCostTerms(matrices, "cost[xa,k=N]");
}

TEST_F(CostConstraintsGolden, CostStateBTerminalStage) {
  const mpcc::Cost cost(mpcc_test::unitTestConfig().cost);
  const mpcc::CostMatrix matrices = costAt(cost, track_, stateB(), mpcc::N);
  const Eigen::MatrixXd expected_q_matrix = matrixFromRows(7, 7, {
      200, 0, 0, -197.10677105106481, 0, 0, 0,
      0, 200, 0, -25.867853213210925, 0, 0, 0,
      0, 0, 0.20000000000000001, 0, 0, 0, 0,
      -197.10677105106481, -25.867853213210925, 0, 197.60112512018551, 0, 0, 0,
      0, 0, 0, 0, 0.20000000000000001, 0, 0,
      0, 0, 0, 0, 0, 0.20000000000000001, 0,
      0, 0, 0, 0, 0, 0, 0.20000000000000001});
  expectNearRel(matrices.Q, expected_q_matrix, "cost[xb,k=N].Q");
  const Eigen::MatrixXd expected_q_vector = matrixFromRows(7, 1, {
      374.64927055183682, 207.29823216180455, -0.028544462279648242, -396.04134118014508, 0, 0, -1});
  expectNearRel(matrices.q, expected_q_vector, "cost[xb,k=N].q");
  expectConstantCostTerms(matrices, "cost[xb,k=N]");
}

TEST_F(CostConstraintsGolden, ConstraintsStateA) {
  const mpcc::MpccConfig cfg = mpcc_test::unitTestConfig();
  const mpcc::Constraints constraints(cfg.model.r_in, cfg.model.r_out);
  const mpcc::ConstraintsMatrix matrices = constraints.getConstraints(track_, stateA());
  const Eigen::MatrixXd expected_c = matrixFromRows(1, 7, {
      -0.14296221618661811, 0.98972814773637252, 0, 0, 0, 0, 0});
  expectNearRel(matrices.C, expected_c, "con[xa].C");
  expectNearRel(matrices.D, matrixFromRows(1, 3, {0, 0, 0}), "con[xa].D");
  expectNearRel(matrices.dl, matrixFromRows(1, 1, {-1.5033299961304001}), "con[xa].dl");
  expectNearRel(matrices.du, matrixFromRows(1, 1, {-0.0033299936124098484}), "con[xa].du");
}

TEST_F(CostConstraintsGolden, ConstraintsStateB) {
  const mpcc::MpccConfig cfg = mpcc_test::unitTestConfig();
  const mpcc::Constraints constraints(cfg.model.r_in, cfg.model.r_out);
  const mpcc::ConstraintsMatrix matrices = constraints.getConstraints(track_, stateB());
  const Eigen::MatrixXd expected_c = matrixFromRows(1, 7, {
      -0.14223827065676373, 0.98983244850149943, 0, 0, 0, 0, 0});
  expectNearRel(matrices.C, expected_c, "con[xb].C");
  expectNearRel(matrices.D, matrixFromRows(1, 3, {0, 0, 0}), "con[xb].D");
  expectNearRel(matrices.dl, matrixFromRows(1, 1, {-1.4959745502266728}), "con[xb].dl");
  expectNearRel(matrices.du, matrixFromRows(1, 1, {0.0040254523921775809}), "con[xb].du");
}

/// Unit circle track of section 7.2.
class CircleTrackIntent : public ::testing::Test {
 protected:
  void SetUp() override {
    const mpcc_test::Waypoints waypoints = mpcc_test::unitCircleWaypoints();
    ASSERT_TRUE(track_.setWayPoints(waypoints.x, waypoints.y));
  }

  /// State at the lateral offset @p d to the right of the track point at @p s,
  /// heading along the track, v = vs = 1, delta = 0.
  mpcc::State offsetState(double s, double d) const {
    const Eigen::Vector2d center = track_(s, 0);
    const Eigen::Vector2d tangent = track_(s, 1);
    const Eigen::Vector2d left_normal = Eigen::Vector2d(-tangent(1), tangent(0)) / tangent.norm();
    const Eigen::Vector2d position = center - d * left_normal;
    mpcc::State x;
    x.X = position(0);
    x.Y = position(1);
    x.phi = std::atan2(tangent(1), tangent(0));
    x.s = s;
    x.v = 1.0;
    x.delta = 0.0;
    x.vs = 1.0;
    return x;
  }

  /// Track constraint row of offsetState(s, d): bounds dl, du and value C x.
  struct CorridorSample {
    double dl;
    double cx;
    double du;
  };

  CorridorSample corridorAt(const mpcc::Constraints& constraints, double s, double d) const {
    const mpcc::State x = offsetState(s, d);
    const mpcc::ConstraintsMatrix matrices = constraints.getConstraints(track_, x);
    return {matrices.dl(0), (matrices.C * mpcc::stateToVector(x))(0), matrices.du(0)};
  }

  mpcc::ArcSpline track_;
};

constexpr double kCircleSamples[] = {0.5, 2.0, 4.0};

// Corridor R_in = 1.5 (right), R_out = 0 (left): a point d to the right of the
// track satisfies dl <= C x <= du for 0 <= d <= 1.5 and lies exactly on du for d = 0.
TEST_F(CircleTrackIntent, TrackConstraintsKeepThePointInTheCorridor) {
  const mpcc::Constraints constraints(1.5, 0.0);
  for (const double s : kCircleSamples) {
    SCOPED_TRACE("s = " + mpcc_test::formatDouble(s));
    for (const double d : {0.5, 1.0}) {
      const CorridorSample inside = corridorAt(constraints, s, d);
      EXPECT_LE(inside.dl, inside.cx) << "d = " << d;
      EXPECT_LE(inside.cx, inside.du) << "d = " << d;
    }
    const CorridorSample too_far_right = corridorAt(constraints, s, 1.6);
    EXPECT_LT(too_far_right.cx, too_far_right.dl) << "d = 1.6 must violate the lower bound";
    const CorridorSample left = corridorAt(constraints, s, -0.3);
    EXPECT_GT(left.cx, left.du) << "d = -0.3 must violate the upper bound";
    const CorridorSample on_track = corridorAt(constraints, s, 0.0);
    EXPECT_LE(on_track.dl, on_track.cx) << "d = 0";
    EXPECT_LE(std::fabs(on_track.cx - on_track.du), 1e-9) << "d = 0 must lie on the upper bound";
  }
}

// The quadratic contouring cost, linearized at d = 0, is minimal at the
// preserved offset kContouringOffset = 0.8 m to the right (P1) and symmetric about it.
TEST_F(CircleTrackIntent, ContouringCostIsMinimalAtTheOffset) {
  const mpcc::Cost cost(mpcc_test::unitTestConfig().cost);
  for (const double s : kCircleSamples) {
    SCOPED_TRACE("s = " + mpcc_test::formatDouble(s));
    const mpcc::CostMatrix matrices = cost.getCost(track_, offsetState(s, 0.0), 1);
    const auto cost_at = [&](double d) {
      const mpcc::StateVector v = mpcc::stateToVector(offsetState(s, d));
      return (0.5 * v.transpose() * matrices.Q * v + matrices.q.transpose() * v)(0);
    };
    const double j_zero = cost_at(0.0);
    EXPECT_LT(cost_at(0.8), cost_at(0.5));
    EXPECT_LT(cost_at(0.5), j_zero);
    EXPECT_LE(std::fabs(j_zero - cost_at(1.6)), 1e-6 * std::fabs(j_zero));
    EXPECT_GT(cost_at(-0.3), j_zero);
  }
}

// L1a: loading the configuration and constructing the core classes writes
// nothing to stdout or stderr.
TEST(CoreSilence, ConstructorsDoNotWriteToStdout) {
  const mpcc::MpccConfig config = mpcc_test::unitTestConfig();
  const std::string example_file = std::string(MPCC_SOURCE_DIR) + "/config/example/config.json";
  const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
  bool accepted = false;
  std::string load_error;

  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  {
    try {
      mpcc::loadMpccConfig(example_file);
    } catch (const mpcc::ConfigError& e) {
      load_error = e.what();
    }
    const mpcc::Model model(config.model.car_l, kTs);
    const mpcc::Integrator integrator(model);
    const mpcc::Cost cost(config.cost);
    const mpcc::Constraints constraints(config.model.r_in, config.model.r_out);
    const mpcc::Bounds bounds(config.bounds);
    const mpcc::Normalization normalization(config.normalization);
    mpcc::ArcSpline track;
    accepted = track.setWayPoints(waypoints.x, waypoints.y);
  }
  const std::string error_output = testing::internal::GetCapturedStderr();
  const std::string output = testing::internal::GetCapturedStdout();

  EXPECT_EQ(load_error, "");
  EXPECT_TRUE(accepted);
  EXPECT_EQ(output, "");
  EXPECT_EQ(error_output, "");
}

/// Normalization of Appendix C: X 2, Y 2, phi 1, s 4, v 1, delta 0.5, vs 1, a 1, dDelta 0.5, dVs 1.
/// All factors are powers of two, so every scaled value below is exact.
class NormalizationTest : public ::testing::Test {
 protected:
  NormalizationTest() : normalization_(mpcc_test::goldenConfig().normalization) {}

  /// Diagonal of T_x in si_index order.
  static mpcc::StateVector stateScale() {
    mpcc::StateVector scale;
    scale << 2, 2, 1, 4, 1, 0.5, 1;
    return scale;
  }

  /// Diagonal of T_u in si_index order.
  static mpcc::InputVector inputScale() {
    mpcc::InputVector scale;
    scale << 1, 0.5, 1;
    return scale;
  }

  mpcc::Normalization normalization_;
};

TEST_F(NormalizationTest, ScalingMatricesAreDiagonal) {
  EXPECT_EQ(normalization_.Tx(), mpcc::TX_MPC(stateScale().asDiagonal()));
  EXPECT_EQ(normalization_.TxInv(), mpcc::TX_MPC(stateScale().cwiseInverse().asDiagonal()));
  EXPECT_EQ(normalization_.Tu(), mpcc::TU_MPC(inputScale().asDiagonal()));
  EXPECT_EQ(normalization_.TuInv(), mpcc::TU_MPC(inputScale().cwiseInverse().asDiagonal()));
  EXPECT_EQ(normalization_.Tslack(), mpcc::TS_MPC(mpcc::TS_MPC::Identity()));
  EXPECT_EQ(normalization_.TslackInv(), mpcc::TS_MPC(mpcc::TS_MPC::Identity()));
}

TEST_F(NormalizationTest, DenormalizeInvertsNormalizeState) {
  const mpcc::State x{0.3, -0.7, 0.2, 1.1, 0.8, 0.15, 0.75};
  const mpcc::State normalized = normalization_.normalizeState(x);
  expectNearRel(mpcc::stateToVector(normalized),
                matrixFromRows(7, 1, {0.15, -0.35, 0.2, 0.275, 0.8, 0.3, 0.75}), "normalizeState");

  mpcc::Horizon horizon;
  for (mpcc::OptVariables& stage : horizon) {
    stage.xk = normalized;
    stage.uk = {0.2, -0.2, 0.05};
  }
  const mpcc::Horizon denormalized = normalization_.denormalize(horizon);
  for (const mpcc::OptVariables& stage : denormalized) {
    expectNearRel(mpcc::stateToVector(stage.xk), mpcc::stateToVector(x), "denormalize(x)");
    expectNearRel(mpcc::inputToVector(stage.uk), matrixFromRows(3, 1, {0.2, -0.1, 0.05}),
                  "denormalize(u)");
  }
}

// With all-ones stage data, T_x Q T_x = t_x t_x^T, T_x^-1 A T_x = (1 / t_x) t_x^T, C T_x = t_x^T, ...
TEST_F(NormalizationTest, StageMatricesAreScaled) {
  const mpcc::StateVector tx = stateScale();
  const mpcc::InputVector tu = inputScale();
  const mpcc::StateVector tx_inv = tx.cwiseInverse();

  mpcc::CostMatrix cost;
  cost.Q = mpcc::Q_MPC::Ones();
  cost.R = mpcc::R_MPC::Ones();
  cost.S = mpcc::S_MPC::Ones();
  cost.q = mpcc::q_MPC::Ones();
  cost.r = mpcc::r_MPC::Ones();
  cost.Z = mpcc::Z_MPC::Constant(3.0);
  cost.z = mpcc::z_MPC::Constant(5.0);
  const mpcc::CostMatrix normalized_cost = normalization_.normalizeCost(cost);
  EXPECT_EQ(normalized_cost.Q, mpcc::Q_MPC(tx * tx.transpose()));
  EXPECT_EQ(normalized_cost.R, mpcc::R_MPC(tu * tu.transpose()));
  EXPECT_EQ(normalized_cost.S, mpcc::S_MPC(mpcc::S_MPC::Zero())) << "S is dropped (P6)";
  EXPECT_EQ(normalized_cost.q, tx);
  EXPECT_EQ(normalized_cost.r, tu);
  EXPECT_EQ(normalized_cost.Z, cost.Z);
  EXPECT_EQ(normalized_cost.z, cost.z);

  mpcc::LinModelMatrix lin_model;
  lin_model.A = mpcc::A_MPC::Ones();
  lin_model.B = mpcc::B_MPC::Ones();
  lin_model.g = mpcc::g_MPC::Ones();
  const mpcc::LinModelMatrix normalized_model = normalization_.normalizeDynamics(lin_model);
  EXPECT_EQ(normalized_model.A, mpcc::A_MPC(tx_inv * tx.transpose()));
  EXPECT_EQ(normalized_model.B, mpcc::B_MPC(tx_inv * tu.transpose()));
  EXPECT_EQ(normalized_model.g, tx_inv);

  mpcc::ConstraintsMatrix constraints;
  constraints.C = mpcc::C_MPC::Ones();
  constraints.D = mpcc::D_MPC::Ones();
  constraints.dl = mpcc::d_MPC::Constant(-2.0);
  constraints.du = mpcc::d_MPC::Constant(3.0);
  const mpcc::ConstraintsMatrix normalized_constraints =
      normalization_.normalizeConstraints(constraints);
  EXPECT_EQ(normalized_constraints.C, mpcc::C_MPC(tx.transpose()));
  EXPECT_EQ(normalized_constraints.D, mpcc::D_MPC(tu.transpose()));
  EXPECT_EQ(normalized_constraints.dl, constraints.dl);
  EXPECT_EQ(normalized_constraints.du, constraints.du);
}

}  // namespace
