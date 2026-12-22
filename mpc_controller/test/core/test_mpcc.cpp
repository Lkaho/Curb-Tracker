// Tests of the SQP loop mpcc::Mpcc with a mock solver (docs/REFACTOR_PLAN.md
// section 7.4): the exact SQP update (every QP solution with status <= 1 is
// mixed into the current guess, P12), the normalized x0 passed to the solver,
// the failure threshold max(n_sqp - 1, 1), the warm start reset after n_reset
// failed calls with a counter that is not cleared (P12), and the number of
// solver calls per solve().

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/config.h"
#include "mpc_controller/core/mpcc.h"
#include "mpc_controller/core/normalization.h"
#include "mpc_controller/core/solver_interface.h"
#include "mpc_controller/core/stage.h"
#include "mpc_controller/core/types.h"

#include "test_configs.h"
#include "test_utils.h"

namespace {

/// State shared between a MockSolver and the test.
struct MockState {
  int calls = 0;              // number of solveMPC calls
  mpcc::State last_x0;        // x0 of the last call (normalized)
  std::vector<int> statuses;  // status sequence, used cyclically
  std::size_t next = 0;       // index of the next status
};

/// Returns a fixed horizon M (normalized coordinates) with [0].xk replaced by
/// the received x0, like OsqpInterface::solveMPC, and the statuses in turn.
class MockSolver : public mpcc::SolverInterface {
 public:
  MockSolver(const mpcc::Horizon& horizon, std::shared_ptr<MockState> state)
      : horizon_(horizon), state_(std::move(state)) {}

  mpcc::Horizon solveMPC(std::array<mpcc::Stage, mpcc::N + 1>& /*stages*/, const mpcc::State& x0,
                         int* status) override {
    ++state_->calls;
    state_->last_x0 = x0;
    mpcc::Horizon out = horizon_;
    out[0].xk = x0;
    *status = state_->statuses[state_->next++ % state_->statuses.size()];
    return out;
  }

 private:
  mpcc::Horizon horizon_;
  std::shared_ptr<MockState> state_;
};

/// Mock solution M: every component non-zero, |value| <= 2, alternating signs,
/// so that it differs from any warm start.
mpcc::Horizon mockHorizon() {
  mpcc::Horizon horizon;
  for (int k = 0; k <= mpcc::N; ++k) {
    mpcc::StateVector x;
    for (int j = 0; j < mpcc::NX; ++j) {
      x(j) = ((k + j) % 2 == 0 ? 1.0 : -1.0) * (0.3 + 0.1 * j + 0.03 * k);
    }
    mpcc::InputVector u;
    for (int j = 0; j < mpcc::NU; ++j) {
      u(j) = ((k + j) % 2 == 0 ? -1.0 : 1.0) * (0.2 + 0.15 * j + 0.02 * k);
    }
    horizon[k].xk = mpcc::vectorToState(x);
    horizon[k].uk = mpcc::vectorToInput(u);
  }
  return horizon;
}

/// Track of Appendix B.
mpcc::ArcSpline goldenTrack() {
  const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
  mpcc::ArcSpline track;
  EXPECT_TRUE(track.setWayPoints(waypoints.x, waypoints.y));
  return track;
}

/// Measured state near the track, with s projected and unwrapped (precondition of solve).
mpcc::State measuredState(const mpcc::ArcSpline& track) {
  mpcc::State x0;
  x0.X = 0.3;
  x0.Y = -0.7;
  x0.phi = 0.2;
  x0.v = 0.8;
  x0.delta = 0.15;
  x0.vs = 0.75;
  x0.s = track.findS(Eigen::Vector2d(x0.X, x0.Y));
  x0.unwrap(track.length());
  return x0;
}

/// Expects |actual - expected| <= 1e-12 * max(1, |expected|).
void expectNear12(double actual, double expected, const std::string& label) {
  EXPECT_LE(std::fabs(actual - expected), 1e-12 * std::max(1.0, std::fabs(expected)))
      << label << ": actual " << mpcc_test::formatDouble(actual) << ", expected "
      << mpcc_test::formatDouble(expected);
}

/// Expects horizon == a * d + b * w for every xk and uk component, k = 0..N.
void expectMixture(const mpcc::Horizon& horizon, double a, const mpcc::Horizon& d, double b,
                   const mpcc::Horizon& w) {
  for (int k = 0; k <= mpcc::N; ++k) {
    const mpcc::StateVector x = mpcc::stateToVector(horizon[k].xk);
    const mpcc::StateVector xd = mpcc::stateToVector(d[k].xk);
    const mpcc::StateVector xw = mpcc::stateToVector(w[k].xk);
    for (int j = 0; j < mpcc::NX; ++j) {
      expectNear12(x(j), a * xd(j) + b * xw(j),
                   "xk(" + std::to_string(j) + ") of stage " + std::to_string(k));
    }
    const mpcc::InputVector u = mpcc::inputToVector(horizon[k].uk);
    const mpcc::InputVector ud = mpcc::inputToVector(d[k].uk);
    const mpcc::InputVector uw = mpcc::inputToVector(w[k].uk);
    for (int j = 0; j < mpcc::NU; ++j) {
      expectNear12(u(j), a * ud(j) + b * uw(j),
                   "uk(" + std::to_string(j) + ") of stage " + std::to_string(k));
    }
  }
}

/// Expects every xk and uk component of @p actual to equal the one of @p expected exactly.
void expectHorizonEq(const mpcc::Horizon& actual, const mpcc::Horizon& expected,
                     const std::string& label) {
  for (int k = 0; k <= mpcc::N; ++k) {
    const mpcc::StateVector xa = mpcc::stateToVector(actual[k].xk);
    const mpcc::StateVector xe = mpcc::stateToVector(expected[k].xk);
    for (int j = 0; j < mpcc::NX; ++j) {
      EXPECT_EQ(xa(j), xe(j)) << label << ": xk(" << j << ") of stage " << k;
    }
    const mpcc::InputVector ua = mpcc::inputToVector(actual[k].uk);
    const mpcc::InputVector ue = mpcc::inputToVector(expected[k].uk);
    for (int j = 0; j < mpcc::NU; ++j) {
      EXPECT_EQ(ua(j), ue(j)) << label << ": uk(" << j << ") of stage " << k;
    }
  }
}

/// Denormalized mock solution d = denormalize(M'), M' = M with [0].xk = received x0.
mpcc::Horizon denormalizedMock(const mpcc::MpccConfig& config, const MockState& state) {
  mpcc::Horizon m_prime = mockHorizon();
  m_prime[0].xk = state.last_x0;
  return mpcc::Normalization(config.normalization).denormalize(m_prime);
}

/// Mpcc with a MockSolver that returns mockHorizon() and the given statuses.
struct MockedMpcc {
  MockedMpcc(const mpcc::MpccConfig& config, std::vector<int> statuses)
      : state(std::make_shared<MockState>()),
        mpcc(config, std::make_unique<MockSolver>(mockHorizon(), state)) {
    state->statuses = std::move(statuses);
  }

  /// solve() that also expects exactly n_sqp solver calls.
  mpcc::MpccSolveResult solve(const mpcc::State& x0, const mpcc::ArcSpline& track, int n_sqp) {
    const int calls_before = state->calls;
    mpcc::MpccSolveResult result = mpcc.solve(x0, track);
    EXPECT_EQ(state->calls - calls_before, n_sqp);
    return result;
  }

  std::shared_ptr<MockState> state;
  mpcc::Mpcc mpcc;
};

TEST(Mpcc, OneSqpIterationMixesTheSolutionIntoTheWarmStart) {
  mpcc::MpccConfig config = mpcc_test::goldenConfig();
  config.solver.n_sqp = 1;
  const mpcc::ArcSpline track = goldenTrack();
  const mpcc::State x0 = measuredState(track);
  MockedMpcc mocked(config, {1});

  const mpcc::MpccSolveResult result = mocked.solve(x0, track, 1);

  const double m = config.solver.sqp_mixing;
  const mpcc::Horizon d = denormalizedMock(config, *mocked.state);
  expectMixture(result.horizon, m, d, 1.0 - m, result.warm_start);
  EXPECT_EQ(result.failed_qp_solves, 1);
  EXPECT_EQ(result.consecutive_failed_ticks, 1);
  EXPECT_EQ(result.last_status, 1);
  EXPECT_TRUE(result.warm_start_regenerated);
  EXPECT_FALSE(result.warm_start_reset);
}

TEST(Mpcc, TwoSqpIterationsMixIntoTheCurrentGuess) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  ASSERT_EQ(config.solver.n_sqp, 2);
  const mpcc::ArcSpline track = goldenTrack();
  const mpcc::State x0 = measuredState(track);
  MockedMpcc mocked(config, {1});

  const mpcc::MpccSolveResult result = mocked.solve(x0, track, 2);

  const double m = config.solver.sqp_mixing;
  const double w_weight = (1.0 - m) * (1.0 - m);
  const mpcc::Horizon d = denormalizedMock(config, *mocked.state);
  expectMixture(result.horizon, 1.0 - w_weight, d, w_weight, result.warm_start);
  EXPECT_EQ(result.failed_qp_solves, 2);
  EXPECT_EQ(result.last_status, 1);

  const mpcc::StateVector x0_vec = mpcc::stateToVector(x0);
  const mpcc::StateVector h0 = mpcc::stateToVector(result.horizon[0].xk);
  const mpcc::StateVector received = mpcc::stateToVector(mocked.state->last_x0);
  const mpcc::StateVector expected_received =
      mpcc::stateToVector(mpcc::Normalization(config.normalization).normalizeState(x0));
  for (int j = 0; j < mpcc::NX; ++j) {
    EXPECT_LE(std::fabs(h0(j) - x0_vec(j)), 1e-12) << "horizon[0].xk(" << j << ")";
    EXPECT_LE(std::fabs(received(j) - expected_received(j)), 1e-12) << "received x0(" << j << ")";
  }
}

TEST(Mpcc, FailedCallsResetTheWarmStartWithoutClearingTheCounter) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  ASSERT_EQ(config.solver.n_sqp, 2);
  ASSERT_EQ(config.solver.n_reset, 5);
  const mpcc::ArcSpline track = goldenTrack();
  const mpcc::State x0 = measuredState(track);
  MockedMpcc mocked(config, {2});

  for (int call = 1; call <= 7; ++call) {
    const mpcc::MpccSolveResult result = mocked.solve(x0, track, 2);
    const std::string label = "call " + std::to_string(call);
    expectHorizonEq(result.horizon, result.warm_start, label);
    EXPECT_EQ(result.warm_start_regenerated, call == 1 || call == 6 || call == 7) << label;
    EXPECT_EQ(result.warm_start_reset, call >= 5) << label;
    EXPECT_EQ(result.consecutive_failed_ticks, call) << label;
    EXPECT_EQ(result.failed_qp_solves, 2) << label;
    EXPECT_EQ(result.last_status, 2) << label;
  }

  mocked.state->statuses = {0};
  const mpcc::MpccSolveResult result = mocked.solve(x0, track, 2);
  EXPECT_EQ(result.failed_qp_solves, 0);
  EXPECT_EQ(result.consecutive_failed_ticks, 0);
  EXPECT_FALSE(result.warm_start_reset);
  EXPECT_TRUE(result.warm_start_regenerated);
  EXPECT_EQ(result.last_status, 0);
}

TEST(Mpcc, FailureThresholdIsNsqpMinusOne) {
  mpcc::MpccConfig config = mpcc_test::goldenConfig();
  config.solver.n_sqp = 3;
  const mpcc::ArcSpline track = goldenTrack();
  const mpcc::State x0 = measuredState(track);

  {
    MockedMpcc mocked(config, {2, 0, 0});
    const mpcc::MpccSolveResult result = mocked.solve(x0, track, 3);
    EXPECT_EQ(result.failed_qp_solves, 1);
    EXPECT_EQ(result.consecutive_failed_ticks, 0);
    EXPECT_EQ(result.last_status, 0);
    EXPECT_FALSE(result.warm_start_reset);
  }
  {
    MockedMpcc mocked(config, {2, 2, 0});
    const mpcc::MpccSolveResult result = mocked.solve(x0, track, 3);
    EXPECT_EQ(result.failed_qp_solves, 2);
    EXPECT_EQ(result.consecutive_failed_ticks, 1);
    EXPECT_EQ(result.last_status, 0);
    EXPECT_FALSE(result.warm_start_reset);
  }
}

}  // namespace
