// Tests of mpcc::Model and mpcc::Integrator: characterization ("golden") values
// of the original classes (docs/REFACTOR_PLAN.md, Appendix B; tolerance
// |a - b| <= 1e-9 * max(1, |b|)) and the intent of the former src/Tests checks
// (REFACTOR_PLAN.md section 7.2): Euler forward and RK4 agree for one step, and
// the discretized linear model reproduces RK4 at and near its linearization point.

#include <string>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/integrator.h"
#include "mpc_controller/core/model.h"
#include "mpc_controller/core/types.h"

#include "test_configs.h"
#include "test_utils.h"

namespace {

using mpcc_test::expectNearRel;
using mpcc_test::matrixFromRows;

constexpr double kTs = 0.05;

// State and input of Appendix B.
mpcc::State stateA() { return {0.3, -0.7, 0.2, 1.1, 0.8, 0.15, 0.75}; }
mpcc::Input inputA() { return {0.2, -0.1, 0.05}; }

TEST(ModelGolden, ModelContinuousDynamics) {
  const mpcc::Model model(mpcc_test::unitTestConfig().model.car_l, kTs);
  const Eigen::MatrixXd expected_f = matrixFromRows(7, 1, {
      0.78405326227299332, 0.15893546463604899, 0.12337568821085312, 0.75, 0.20000000000000001,
      -0.10000000000000001, 0.050000000000000003});
  expectNearRel(model.getF(stateA(), inputA()), expected_f, "getF");
}

TEST(ModelGolden, ModelLinearization) {
  const mpcc::Model model(mpcc_test::unitTestConfig().model.car_l, kTs);
  const mpcc::LinModelMatrix lin_model = model.getLinModel(stateA(), inputA());
  const Eigen::MatrixXd expected_a = matrixFromRows(7, 7, {
      1, 0, -0.0079467732318024495, 0, 0.048972690185295542, -0.00016588351564953666, 0,
      0, 1, 0.039202663113649672, 0, 0.010084612025420086, 0.00081832907400600653, 0,
      0, 0, 1, 0, 0.0077109805131783202, 0.041748647107654219, 0,
      0, 0, 0, 1, 0, 0, 0.050000000000000003,
      0, 0, 0, 0, 1, 0, 0,
      0, 0, 0, 0, 0, 1, 0,
      0, 0, 0, 0, 0, 0, 1});
  expectNearRel(lin_model.A, expected_a, "A");
  const Eigen::MatrixXd expected_b = matrixFromRows(7, 3, {
      0.0012245725771887765, -2.7647252608256112e-06, 0,
      0.00025085575492161027, 1.3638817900100109e-05, 0,
      0.00019277451282945801, 0.0010437161776913554, 0,
      0, 0, 0.0012500000000000002,
      0.050000000000000003, 0, 0,
      0, 0.050000000000000003, 0,
      0, 0, 0.050000000000000003});
  expectNearRel(lin_model.B, expected_b, "B");
  const Eigen::MatrixXd expected_g = matrixFromRows(7, 1, {
      0.0016142371737079219, -0.0079632819838308371, -0.006262297066148133, 0, 0, 0, 0});
  expectNearRel(lin_model.g, expected_g, "g");
}

TEST(ModelGolden, Integrators) {
  const mpcc::Model model(mpcc_test::unitTestConfig().model.car_l, kTs);
  const mpcc::Integrator integrator(model);
  const Eigen::MatrixXd expected_rk4 = matrixFromRows(7, 1, {
      0.33942289529775449, -0.69188256205314203, 0.20610215053660627, 1.1375625,
      0.81000000000000005, 0.14499999999999999, 0.75249999999999995});
  expectNearRel(mpcc::stateToVector(integrator.RK4(stateA(), inputA(), kTs)), expected_rk4, "RK4");
  const Eigen::MatrixXd expected_ef = matrixFromRows(7, 1, {
      0.33920266311364966, -0.69205322676819747, 0.20616878441054268, 1.1375000000000002,
      0.81000000000000005, 0.14499999999999999, 0.75249999999999995});
  expectNearRel(mpcc::stateToVector(integrator.EF(stateA(), inputA(), kTs)), expected_ef, "EF");
  const Eigen::MatrixXd expected_sim = matrixFromRows(7, 1, {
      0.33942289530396452, -0.69188256205730936, 0.20610215053677683, 1.1375625000000005,
      0.80999999999999894, 0.14500000000000055, 0.75249999999999972});
  expectNearRel(mpcc::stateToVector(integrator.simTimeStep(stateA(), inputA(), kTs)), expected_sim,
                "simTimeStep");
}

// Section 7.2: car_l = 0.98, Ts = 0.02 and three deterministic state/input pairs.
constexpr double kIntentCarL = 0.98;
constexpr double kIntentTs = 0.02;

struct IntentCase {
  const char* name;
  mpcc::State x;
  mpcc::Input u;
};

const IntentCase kIntentCases[] = {
    {"p0", {0, 0, 0.3, 2, 1.0, 0.1, 1.0}, {0.2, -0.1, 0}},
    {"p1 (straight)", {0, 0, 0, 0, 1, 0, 1}, {0, 0, 0}},
    {"p2", {0.5, -0.3, -2.0, 1.0, 0.6, -0.4, 0.5}, {-0.5, 0.3, 0.2}},
};

/// ||A x + B u + g - RK4(x, u, Ts)||_2 for the linear model @p lin_model.
double linearModelError(const mpcc::LinModelMatrix& lin_model, const mpcc::Integrator& integrator,
                        const mpcc::State& x, const mpcc::Input& u) {
  const mpcc::StateVector predicted =
      lin_model.A * mpcc::stateToVector(x) + lin_model.B * mpcc::inputToVector(u) + lin_model.g;
  return (predicted - mpcc::stateToVector(integrator.RK4(x, u, kIntentTs))).norm();
}

TEST(ModelIntent, EulerForwardAgreesWithRk4) {
  const mpcc::Model model(kIntentCarL, kIntentTs);
  const mpcc::Integrator integrator(model);
  for (const IntentCase& intent_case : kIntentCases) {
    SCOPED_TRACE(intent_case.name);
    const mpcc::StateVector ef =
        mpcc::stateToVector(integrator.EF(intent_case.x, intent_case.u, kIntentTs));
    const mpcc::StateVector rk4 =
        mpcc::stateToVector(integrator.RK4(intent_case.x, intent_case.u, kIntentTs));
    EXPECT_LE((ef - rk4).norm(), 1e-3);
  }
}

TEST(ModelIntent, LinearModelMatchesRk4AtLinearizationPoint) {
  const mpcc::Model model(kIntentCarL, kIntentTs);
  const mpcc::Integrator integrator(model);
  for (const IntentCase& intent_case : kIntentCases) {
    SCOPED_TRACE(intent_case.name);
    const mpcc::LinModelMatrix lin_model = model.getLinModel(intent_case.x, intent_case.u);
    EXPECT_LE(linearModelError(lin_model, integrator, intent_case.x, intent_case.u), 1e-5);
  }
}

TEST(ModelIntent, LinearModelApproximatesRk4NearLinearizationPoint) {
  const mpcc::Model model(kIntentCarL, kIntentTs);
  const mpcc::Integrator integrator(model);
  for (const IntentCase& intent_case : kIntentCases) {
    SCOPED_TRACE(intent_case.name);
    const mpcc::LinModelMatrix lin_model = model.getLinModel(intent_case.x, intent_case.u);
    mpcc::State perturbed_x = intent_case.x;
    perturbed_x.v += 0.2;
    perturbed_x.phi += 0.05;
    perturbed_x.delta -= 0.05;
    mpcc::Input perturbed_u = intent_case.u;
    perturbed_u.a += 0.1;
    EXPECT_LE(linearModelError(lin_model, integrator, perturbed_x, perturbed_u), 5e-3);
  }
}

}  // namespace
