// Tests of mpcc::OsqpInterface with the full N + 1 stage QP, built with makeStage
// around the warm start of the first control cycle: the solution satisfies the
// linearized dynamics and the bounds and is optimal, also where the track
// constraint needs its slack; one-sided bounds are ignored; and neither an
// earlier QP nor a failed one changes the solution of the next.

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/arc_spline.h"
#include "mpc_controller/core/bounds.h"
#include "mpc_controller/core/config.h"
#include "mpc_controller/core/constraints.h"
#include "mpc_controller/core/cost.h"
#include "mpc_controller/core/model.h"
#include "mpc_controller/core/mpcc.h"
#include "mpc_controller/core/normalization.h"
#include "mpc_controller/core/osqp_interface.h"
#include "mpc_controller/core/stage.h"
#include "mpc_controller/core/types.h"

#include "test_configs.h"
#include "test_utils.h"

namespace {

/// Warm start of the first control cycle, computed like
/// Mpcc::generateNewInitialGuess followed by Mpcc::unwrapInitialGuess (P26, P27).
mpcc::Horizon firstWarmStart(const mpcc::State& x0, const mpcc::ArcSpline& track, double ts,
                             double initial_velocity) {
  mpcc::Horizon guess;
  guess[0].xk = x0;
  guess[0].uk.setZero();
  for (int i = 1; i <= mpcc::N; ++i) {
    guess[i].xk.setZero();
    guess[i].uk.setZero();
    guess[i].xk.s = guess[i - 1].xk.s + ts * initial_velocity;
    const Eigen::Vector2d pos = track(guess[i].xk.s, 0);
    const Eigen::Vector2d dpos = track(guess[i].xk.s, 1);
    guess[i].xk.X = pos(0);
    guess[i].xk.Y = pos(1);
    guess[i].xk.phi = std::atan2(dpos(1), dpos(0));
    guess[i].xk.v = initial_velocity;
    guess[i].xk.vs = initial_velocity;
  }
  const double length = track.length();
  for (int i = 1; i <= mpcc::N; ++i) {
    if (guess[i].xk.phi - guess[i - 1].xk.phi < -M_PI) {
      guess[i].xk.phi += 2.0 * M_PI;
    }
    if (guess[i].xk.phi - guess[i - 1].xk.phi > M_PI) {
      guess[i].xk.phi -= 2.0 * M_PI;
    }
    if (guess[i].xk.s - guess[i - 1].xk.s > length / 2.0) {
      guess[i].xk.s -= length;
    }
  }
  return guess;
}

/// Tolerance of the solution in normalized coordinates.
constexpr double kTolerance = 1e-4;

using Stages = std::array<mpcc::Stage, mpcc::N + 1>;

struct Problem {
  Stages stages;
  mpcc::State x0;  // normalized
};

/// QP of the first control cycle at (0, y) with heading phi, next to a path
/// along the x axis that bends to the left with the given curvature.
Problem makeProblem(double y, double phi, double curvature) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  const double ts = config.solver.Ts;

  std::vector<double> xs;
  std::vector<double> ys;
  for (double x = -2.0; x <= 10.0 + 1e-9; x += 0.05) {
    xs.push_back(x);
    ys.push_back(0.5 * curvature * x * x);
  }
  mpcc::ArcSpline track;
  EXPECT_TRUE(track.setWayPoints(xs, ys));

  mpcc::State x0;
  x0.Y = y;
  x0.phi = phi;
  x0.s = track.findS(Eigen::Vector2d(0.0, y));
  x0.v = 0.3;
  x0.vs = 0.3;

  const mpcc::Model model(config.model.car_l, ts);
  const mpcc::Cost cost(config.cost);
  const mpcc::Constraints constraints(config.model.r_in, config.model.r_out);
  const mpcc::Bounds bounds(config.bounds);
  const mpcc::Normalization norm(config.normalization);

  const mpcc::Horizon guess = firstWarmStart(x0, track, ts, config.model.initial_velocity);
  Problem problem;
  for (int k = 0; k <= mpcc::N; ++k) {
    problem.stages[k] = mpcc::makeStage(guess[k].xk, guess[k].uk, k, track, model, cost,
                                        constraints, bounds, norm, config.model.vx_zero);
  }
  problem.x0 = norm.normalizeState(x0);
  return problem;
}

using Inputs = std::array<mpcc::InputVector, mpcc::N>;

/// The QP as a function of the inputs alone: cost and constraint violation of
/// the states and slacks that follow from them.
struct Evaluation {
  double cost = 0.0;
  double violation = 0.0;  // largest violation of a bound on x or u
  double slack = 0.0;      // largest slack
};

Evaluation evaluate(const Problem& problem, const Inputs& inputs) {
  Evaluation result;
  mpcc::StateVector x = mpcc::stateToVector(problem.x0);
  for (int k = 0; k <= mpcc::N; ++k) {
    const mpcc::Stage& stage = problem.stages[k];
    const mpcc::CostMatrix& c = stage.cost_mat;
    const mpcc::InputVector u = k < mpcc::N ? inputs[k] : mpcc::InputVector(mpcc::InputVector::Zero());
    if (k > 0) {
      result.cost += 0.5 * x.dot(c.Q * x) + c.q.dot(x) + x.dot(c.S * u);
      result.violation = std::max({result.violation, (stage.l_bounds_x - x).maxCoeff(),
                                   (x - stage.u_bounds_x).maxCoeff()});
      const double track = (stage.constraints_mat.C * x + stage.constraints_mat.D * u)(0);
      for (const double s : {std::max(stage.l_bounds_s(0), stage.constraints_mat.dl(0) - track),
                             std::max(stage.u_bounds_s(0), track - stage.constraints_mat.du(0))}) {
        result.cost += 0.5 * c.Z(0, 0) * s * s + c.z(0) * s;
        result.slack = std::max(result.slack, s);
      }
    }
    if (k < mpcc::N) {
      result.cost += 0.5 * u.dot(c.R * u) + c.r.dot(u);
      result.violation = std::max({result.violation, (stage.l_bounds_u - u).maxCoeff(),
                                   (u - stage.u_bounds_u).maxCoeff()});
      x = stage.lin_model.A * x + stage.lin_model.B * u + stage.lin_model.g;
    }
  }
  return result;
}

Inputs inputsOf(const mpcc::Horizon& horizon) {
  Inputs inputs;
  for (int k = 0; k < mpcc::N; ++k) inputs[k] = mpcc::inputToVector(horizon[k].uk);
  return inputs;
}

/// Expects a feasible solution that no small change of one input, or of an
/// input against the next one, improves. The QP is convex.
Evaluation expectOptimal(const Problem& problem, const mpcc::Horizon& solution) {
  mpcc::StateVector x = mpcc::stateToVector(problem.x0);
  EXPECT_EQ(mpcc::stateToVector(solution[0].xk), x);
  for (int k = 0; k < mpcc::N; ++k) {
    const mpcc::LinModelMatrix& lin = problem.stages[k].lin_model;
    x = lin.A * x + lin.B * mpcc::inputToVector(solution[k].uk) + lin.g;
    const mpcc::StateVector next = mpcc::stateToVector(solution[k + 1].xk);
    EXPECT_LE((next - x).lpNorm<Eigen::Infinity>(), kTolerance) << "dynamics of stage " << k;
    x = next;
  }

  const Inputs inputs = inputsOf(solution);
  const Evaluation optimum = evaluate(problem, inputs);
  EXPECT_LE(optimum.violation, kTolerance);
  constexpr double kStep = 0.01;
  int feasible = 0;
  for (int k = 0; k < mpcc::N; ++k) {
    for (int j = 0; j < mpcc::NU; ++j) {
      for (const double step : {-kStep, kStep}) {
        for (const bool against_next : {false, true}) {
          if (against_next && k + 1 == mpcc::N) continue;
          Inputs changed = inputs;
          changed[k](j) += step;
          if (against_next) changed[k + 1](j) -= step;
          const Evaluation other = evaluate(problem, changed);
          if (other.violation > kTolerance) continue;
          ++feasible;
          EXPECT_GE(other.cost, optimum.cost - 1e-6)
              << "u(" << j << ") of stage " << k << " changed by " << step
              << (against_next ? " against the next stage" : "");
        }
      }
    }
  }
  EXPECT_GE(feasible, 100);
  return optimum;
}

void expectSameSolution(const mpcc::Horizon& actual, const mpcc::Horizon& expected) {
  for (int k = 0; k <= mpcc::N; ++k) {
    EXPECT_LE((mpcc::stateToVector(actual[k].xk) - mpcc::stateToVector(expected[k].xk))
                  .lpNorm<Eigen::Infinity>(), 1e-3) << "x of stage " << k;
    if (k == mpcc::N) break;
    EXPECT_LE((mpcc::inputToVector(actual[k].uk) - mpcc::inputToVector(expected[k].uk))
                  .lpNorm<Eigen::Infinity>(), 1e-2) << "u of stage " << k;
  }
}

mpcc::Horizon solve(mpcc::OsqpInterface* solver, Problem problem, int expected_status = 0) {
  int status = -1;
  const mpcc::Horizon solution = solver->solveMPC(problem.stages, problem.x0, &status);
  EXPECT_EQ(status, expected_status);
  return solution;
}

TEST(OsqpInterface, SolutionIsFeasibleAndOptimal) {
  const Problem problem = makeProblem(-0.5, 0.0, 0.0);
  mpcc::OsqpInterface solver;
  const Evaluation optimum = expectOptimal(problem, solve(&solver, problem));
  EXPECT_LE(optimum.slack, kTolerance);
}

TEST(OsqpInterface, SolutionIsOptimalOnABendingPath) {
  const Problem problem = makeProblem(-1.0, 0.2, 0.1);
  mpcc::OsqpInterface solver;
  expectOptimal(problem, solve(&solver, problem));
}

TEST(OsqpInterface, TrackConstraintIsSoftOnBothSides) {
  for (const double y : {-3.0, 1.0}) {
    SCOPED_TRACE(y);
    const Problem problem = makeProblem(y, 0.0, 0.0);
    mpcc::OsqpInterface solver;
    const Evaluation optimum = expectOptimal(problem, solve(&solver, problem));
    EXPECT_GE(optimum.slack, 0.1);
  }
}

// The controller leaves S, r and D zero and has only a small z.
TEST(OsqpInterface, EveryTermOfTheStagesCounts) {
  // At -0.8 the inputs are free, at the others the slack is in use.
  for (const double y : {-0.8, -3.0, 1.0}) {
    SCOPED_TRACE(y);
    Problem problem = makeProblem(y, 0.0, 0.0);
    for (mpcc::Stage& stage : problem.stages) {
      stage.cost_mat.Q += mpcc::Q_MPC::Identity();  // keeps the QP convex
      stage.cost_mat.R += mpcc::R_MPC::Identity();
      stage.cost_mat.S.setConstant(0.1);
      stage.cost_mat.r << 0.5, -0.5, 0.2;
      stage.cost_mat.z.setConstant(200.0);
      stage.constraints_mat.D << 0.1, 0.2, -0.1;
    }
    mpcc::OsqpInterface solver;
    const Evaluation optimum = expectOptimal(problem, solve(&solver, problem));
    if (y != -0.8) {
      EXPECT_GE(optimum.slack, 0.1);
    }
  }
}

TEST(OsqpInterface, BoundsWithOneFiniteSideAreIgnored) {
  Problem unbounded = makeProblem(-0.5, 0.0, 0.0);
  Problem one_sided = unbounded;
  for (int k = 0; k < mpcc::N; ++k) {
    unbounded.stages[k].l_bounds_u(mpcc::si_index.a) = -mpcc::INF;
    unbounded.stages[k].u_bounds_u(mpcc::si_index.a) = mpcc::INF;
    one_sided.stages[k].l_bounds_u(mpcc::si_index.a) = -mpcc::INF;
    one_sided.stages[k].u_bounds_u(mpcc::si_index.a) = -0.5;
  }
  mpcc::OsqpInterface first;
  mpcc::OsqpInterface second;
  // If it were not ignored, the upper bound would keep a below -0.5.
  const mpcc::Horizon expected = solve(&first, unbounded);
  EXPECT_GE(expected[0].uk.a, 0.0);
  expectSameSolution(solve(&second, one_sided), expected);
}

TEST(OsqpInterface, EarlierQpDoesNotChangeTheSolution) {
  const Problem straight = makeProblem(-0.5, 0.0, 0.0);
  const Problem bend = makeProblem(-1.0, 0.2, 0.1);
  mpcc::OsqpInterface fresh;
  const mpcc::Horizon expected = solve(&fresh, bend);

  mpcc::OsqpInterface used;
  solve(&used, straight);
  expectSameSolution(solve(&used, bend), expected);  // more nonzeros than before
  solve(&used, straight);
  expectSameSolution(solve(&used, bend), expected);  // the same nonzeros
}

TEST(OsqpInterface, FailedQpDoesNotAffectTheNextOne) {
  const Problem good = makeProblem(-0.5, 0.0, 0.0);
  Problem infeasible = good;  // v can change by 0.05 per stage
  infeasible.stages[1].l_bounds_x(mpcc::si_index.v) = 0.9;
  Problem crossed = good;  // lower bound above the upper one
  crossed.stages[3].l_bounds_u(mpcc::si_index.a) = 2.0;
  Problem not_a_number = good;
  not_a_number.x0.X = std::numeric_limits<double>::quiet_NaN();

  mpcc::OsqpInterface fresh;
  const mpcc::Horizon expected = solve(&fresh, good);
  mpcc::OsqpInterface used;
  solve(&used, good);
  for (const Problem& bad : {infeasible, crossed, not_a_number}) {
    const mpcc::Horizon failed = solve(&used, bad, 2);
    EXPECT_EQ(failed[0].xk.v, bad.x0.v);
    for (int k = 1; k <= mpcc::N; ++k) {
      EXPECT_TRUE(mpcc::stateToVector(failed[k].xk).allFinite()) << "x of stage " << k;
    }
    expectSameSolution(solve(&used, good), expected);
  }
}

}  // namespace
