// Tests of mpcc::MpccController (docs/REFACTOR_PLAN.md section 7.4): the
// pose/path state machine, the rejection of invalid paths, the initial velocity
// of the first pose (P24), silence, the closed-loop golden data G1 of Appendix C
// (original cmdCallback logic) and the synthetic closed loops S1-S4 with the
// shipped example configuration.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/config.h"
#include "mpc_controller/core/config_loader.h"
#include "mpc_controller/core/controller.h"
#include "mpc_controller/core/types.h"

#include "test_configs.h"
#include "test_utils.h"

namespace {

/// Bit pattern of @p value, to compare doubles bitwise.
std::uint64_t bitsOf(double value) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

double straightCurb(double /*x*/) { return 0.0; }

double sineCurb(double x) { return 0.5 * std::sin(0.3 * x); }

/// Path of the closed loops: the curb y = f(x) for x in [X - 2, X + 3] with a
/// 0.05 step (the cropped window of curb_detection), rotated by @p rotation.
mpcc_test::Waypoints windowPath(double X, double (*f)(double), double rotation) {
  const double c = std::cos(rotation);
  const double s = std::sin(rotation);
  mpcc_test::Waypoints waypoints;
  for (double x = X - 2.0; x <= X + 3.0 + 1e-9; x += 0.05) {
    const double y = f(x);
    waypoints.x.push_back(c * x - s * y);
    waypoints.y.push_back(s * x + c * y);
  }
  return waypoints;
}

TEST(MpccController, StepNeedsPoseAndPath) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
  {
    mpcc::MpccController controller(config);
    EXPECT_FALSE(controller.hasPose());
    EXPECT_FALSE(controller.hasPath());
    EXPECT_FALSE(controller.step().has_value());
  }
  {
    mpcc::MpccController controller(config);
    ASSERT_TRUE(controller.setPath(waypoints.x, waypoints.y));
    EXPECT_TRUE(controller.hasPath());
    EXPECT_FALSE(controller.hasPose());
    EXPECT_FALSE(controller.step().has_value());
  }
  {
    mpcc::MpccController controller(config);
    controller.setPose(0.0, -0.8, 0.0);
    EXPECT_TRUE(controller.hasPose());
    EXPECT_FALSE(controller.hasPath());
    EXPECT_FALSE(controller.step().has_value());
  }
}

TEST(MpccController, RejectedPathKeepsThePreviousPath) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  const std::vector<std::vector<double>> invalid_x = {
      {0.0, 1.0}, {0.0, 1.0, 2.0}, {0.0, std::numeric_limits<double>::quiet_NaN(), 2.0}};
  const std::vector<std::vector<double>> invalid_y = {
      {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0, 0.0}};
  const char* const labels[] = {"2 points", "unequal lengths", "NaN"};

  mpcc::MpccController fresh(config);
  for (std::size_t i = 0; i < invalid_x.size(); ++i) {
    EXPECT_FALSE(fresh.setPath(invalid_x[i], invalid_y[i])) << labels[i];
    EXPECT_FALSE(fresh.hasPath()) << labels[i];
  }

  mpcc::MpccController controller(config);
  const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
  ASSERT_TRUE(controller.setPath(waypoints.x, waypoints.y));
  const Eigen::Vector2d p(1.0, 0.5);
  const double length = controller.path().length();
  const double s = controller.path().findS(p);
  for (std::size_t i = 0; i < invalid_x.size(); ++i) {
    EXPECT_FALSE(controller.setPath(invalid_x[i], invalid_y[i])) << labels[i];
    EXPECT_TRUE(controller.hasPath()) << labels[i];
    EXPECT_EQ(bitsOf(controller.path().length()), bitsOf(length)) << labels[i];
    EXPECT_EQ(bitsOf(controller.path().findS(p)), bitsOf(s)) << labels[i];
  }
}

TEST(MpccController, FirstPoseSetsTheInitialVelocity) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  const double initial_velocity = config.model.initial_velocity;
  mpcc::MpccController controller(config);

  controller.setPose(0.0, -1.1, 0.1);
  EXPECT_EQ(controller.state().v, initial_velocity);
  EXPECT_EQ(controller.state().vs, initial_velocity);
  EXPECT_EQ(controller.state().X, 0.0);
  EXPECT_EQ(controller.state().Y, -1.1);
  EXPECT_EQ(controller.state().phi, 0.1);

  const mpcc_test::Waypoints waypoints = windowPath(0.0, sineCurb, 0.0);
  ASSERT_TRUE(controller.setPath(waypoints.x, waypoints.y));
  ASSERT_TRUE(controller.step().has_value());
  const mpcc::State after_step = controller.state();
  ASSERT_NE(after_step.v, initial_velocity);

  controller.setPose(0.02, -1.09, 0.11);
  EXPECT_EQ(controller.state().v, after_step.v);
  EXPECT_EQ(controller.state().vs, after_step.vs);
  EXPECT_EQ(controller.state().delta, after_step.delta);
  EXPECT_EQ(controller.state().X, 0.02);
  EXPECT_EQ(controller.state().Y, -1.09);
  EXPECT_EQ(controller.state().phi, 0.11);
}

TEST(MpccController, DoesNotWriteToStdoutOrStderr) {
  const mpcc::MpccConfig config = mpcc_test::goldenConfig();
  const mpcc_test::Waypoints waypoints = windowPath(0.0, sineCurb, 0.0);
  bool accepted = false;
  int steps = 0;

  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  {
    mpcc::MpccController controller(config);
    accepted = controller.setPath(waypoints.x, waypoints.y);
    controller.setPose(0.0, -1.1, 0.1);
    for (int i = 0; i < 3; ++i) {
      if (controller.step().has_value()) {
        ++steps;
      }
    }
  }
  const std::string error_output = testing::internal::GetCapturedStderr();
  const std::string output = testing::internal::GetCapturedStdout();

  EXPECT_TRUE(accepted);
  EXPECT_EQ(steps, 3);
  EXPECT_EQ(output, "");
  EXPECT_EQ(error_output, "");
}

// Closed-loop golden data G1 (REFACTOR_PLAN.md Appendix C): (linear, angular)
// of the 60 cycles and the final pose, produced by the original cmdCallback
// logic.
constexpr double kG1Commands[60][2] = {
    {0.34799999999998416, 0.011165786604357552}, {0.39599999999998498, 0.026365046234802528},
    {0.44399999999995804, 0.044367523408825355}, {0.49199999999995608, 0.064690883583662651},
    {0.53999999999995363, 0.086837159013935045}, {0.58799999999995167, 0.11028301573945759},
    {0.63599999999994972, 0.1344629943456577},   {0.68399999999994221, 0.15878663229474235},
    {0.73199999999994025, 0.18266259308696881}, {0.7799999999999383, 0.20548609740427845},
    {0.82799999999957552, 0.22665833230289315}, {0.87599999999830236, 0.24573179353091337},
    {0.9156034853891013, 0.26224877374814232},  {0.95137716812206041, 0.27319372735590086},
    {0.9784963883575879, 0.27979153079951696},  {0.98958157633356114, 0.28077794017501895},
    {0.99779094455368011, 0.27415138432720165}, {0.99991163778192704, 0.26417299560620772},
    {0.99999646550993004, 0.25044330274454635}, {0.99999985862027274, 0.23449791955786364},
    {0.99999999434480435, 0.21706426804546902}, {0.99999999977378384, 0.19868412066860081},
    {0.99999999999072142, 0.17949499296126742}, {0.99999999999962541, 0.15979719572084533},
    {0.99999999999998068, 0.1397700655072113},  {0.99999999999999178, 0.11957130540386102},
    {0.99999999999785461, 0.099340623387673577}, {0.9999999999968332, 0.079202380592961016},
    {0.99999999999790457, 0.05926564589345152}, {0.99999999999444622, 0.039630675402297831},
    {0.99999408333616069, 0.020297408015489096}, {0.9999538675140105, 0.0015835746788224476},
    {0.99990385085605071, -0.016577357943882258}, {0.99977723331111856, -0.034105218449254945},
    {0.99955198791964106, -0.050924699240783473}, {0.99921562278103759, -0.066966731785997477},
    {0.99876324169057207, -0.082169168013815033}, {0.99819584076984635, -0.096477325867541042},
    {0.99751898074908119, -0.1098443914236399},   {0.99674158047937866, -0.1222317013739349},
    {0.99161584908308487, -0.13371615927352842},  {0.98792206937556504, -0.14338209773032135},
    {0.98555071994277021, -0.1521643018928916},   {0.98412030873830858, -0.16009141133484867},
    {0.98332619582117342, -0.16713784120635095},  {0.9829318059498291, -0.17327934695541114},
    {0.98275999823353644, -0.17849755092167446},  {0.98268377645819505, -0.1827829249298899},
    {0.98261705665596755, -0.18613628873007962},  {0.98250603188431906, -0.18856913946004356},
    {0.98064912768179502, -0.19027408852642233},  {0.97919953162714157, -0.19060304435484982},
    {0.97825379672521673, -0.19019796135637393},  {0.97765322872911598, -0.18912655467763551},
    {0.97727651984260344, -0.18740604834289407},  {0.97703346752056253, -0.18506167150143046},
    {0.97685955903173616, -0.18212578277974559},  {0.97671085005782898, -0.17863676528494071},
    {0.97655932547186719, -0.17463773989508466},  {0.97638886812055548, -0.17017524318147564}
};
constexpr double kG1FinalX = 2.6439768649064552;
constexpr double kG1FinalY = -0.41338620209214033;
constexpr double kG1FinalPhi = 0.14235895658539999;

TEST(MpccControllerGolden, ClosedLoopG1) {
  mpcc::MpccController controller(mpcc_test::goldenConfig());
  double X = 0.0;
  double Y = -1.1;
  double phi = 0.1;
  int failed_qp_solves = 0;
  double max_deviation = 0.0;
  for (int k = 0; k < 60; ++k) {
    if (k % 10 == 0) {
      const mpcc_test::Waypoints waypoints = windowPath(X, sineCurb, 0.0);
      ASSERT_TRUE(controller.setPath(waypoints.x, waypoints.y)) << "cycle " << k;
    }
    controller.setPose(X, Y, phi);
    const std::optional<mpcc::ControllerStep> step = controller.step();
    ASSERT_TRUE(step.has_value()) << "cycle " << k;
    const double lin = step->command.linear;
    const double ang = step->command.angular;
    failed_qp_solves += step->solve.failed_qp_solves;
    EXPECT_LE(std::fabs(lin - kG1Commands[k][0]), 1e-4) << "linear of cycle " << k;
    EXPECT_LE(std::fabs(ang - kG1Commands[k][1]), 1e-4) << "angular of cycle " << k;
    max_deviation = std::max({max_deviation, std::fabs(lin - kG1Commands[k][0]),
                              std::fabs(ang - kG1Commands[k][1])});
    for (int j = 0; j < 50; ++j) {
      X += lin * std::cos(phi) * 0.001;
      Y += lin * std::sin(phi) * 0.001;
      phi += ang * 0.001;
    }
  }
  EXPECT_LE(std::fabs(X - kG1FinalX), 1e-4);
  EXPECT_LE(std::fabs(Y - kG1FinalY), 1e-4);
  EXPECT_LE(std::fabs(phi - kG1FinalPhi), 1e-4);
  max_deviation = std::max({max_deviation, std::fabs(X - kG1FinalX), std::fabs(Y - kG1FinalY),
                            std::fabs(phi - kG1FinalPhi)});
  EXPECT_EQ(failed_qp_solves, 0);
  RecordProperty("max_deviation", mpcc_test::formatDouble(max_deviation));
}

/// Synthetic closed loop (REFACTOR_PLAN.md section 7.4): curb y = f(x) in a
/// local frame that is rotated by `rotation` into the world frame.
struct Scenario {
  double (*f)(double);
  double x0;
  double y0;
  double phi0;
  double rotation;
  int cycles;
  double min_final_x;  // lower bound of the final local X
};

struct ClosedLoopMetrics {
  double max_offset_error = 0.0;  // max |offset - 0.8| over the cycles k >= 60
  double final_x = 0.0;           // final local X
  int failed_qp_solves = 0;
  int qp_solves = 0;
  double min_phiw = std::numeric_limits<double>::infinity();   // fed (wrapped) yaw
  double max_phiw = -std::numeric_limits<double>::infinity();
};

/// Runs the scenario with the shipped example configuration. The unicycle plant
/// is driven by the commands with 50 Euler steps of 1 ms per cycle; the path
/// window is renewed every 10 cycles; the pose is fed in the world frame with
/// the yaw wrapped to (-pi, pi] like odometry (P23).
void runClosedLoop(const Scenario& scenario, ClosedLoopMetrics* metrics) {
  const mpcc::MpccConfig config =
      mpcc::loadMpccConfig(std::string(MPCC_SOURCE_DIR) + "/config/example/config.json").config;
  mpcc::MpccController controller(config);
  const double c = std::cos(scenario.rotation);
  const double s = std::sin(scenario.rotation);
  double X = scenario.x0;
  double Y = scenario.y0;
  double phi = scenario.phi0;
  for (int k = 0; k < scenario.cycles; ++k) {
    if (k % 10 == 0) {
      const mpcc_test::Waypoints waypoints = windowPath(X, scenario.f, scenario.rotation);
      ASSERT_TRUE(controller.setPath(waypoints.x, waypoints.y)) << "cycle " << k;
    }
    const double phiw =
        std::atan2(std::sin(phi + scenario.rotation), std::cos(phi + scenario.rotation));
    metrics->min_phiw = std::min(metrics->min_phiw, phiw);
    metrics->max_phiw = std::max(metrics->max_phiw, phiw);
    controller.setPose(c * X - s * Y, s * X + c * Y, phiw);
    const std::optional<mpcc::ControllerStep> step = controller.step();
    ASSERT_TRUE(step.has_value()) << "cycle " << k;
    const double lin = step->command.linear;
    const double ang = step->command.angular;
    ASSERT_TRUE(std::isfinite(lin) && std::isfinite(ang))
        << "cycle " << k << ": linear " << lin << ", angular " << ang;
    metrics->failed_qp_solves += step->solve.failed_qp_solves;
    metrics->qp_solves += config.solver.n_sqp;
    for (int j = 0; j < 50; ++j) {
      X += lin * std::cos(phi) * 0.001;
      Y += lin * std::sin(phi) * 0.001;
      phi += ang * 0.001;
    }

    // Signed distance to the curb, positive to the right of it: dense search
    // for the closest curb point, side from the cross product with the tangent.
    double best = std::numeric_limits<double>::infinity();
    double bx = 0.0;
    for (double x = X - 2; x <= X + 2; x += 0.001) {
      const double distance = std::hypot(x - X, scenario.f(x) - Y);
      if (distance < best) {
        best = distance;
        bx = x;
      }
    }
    const double tx = 1.0;
    const double ty = (scenario.f(bx + 1e-4) - scenario.f(bx - 1e-4)) / 2e-4;
    const double cross = tx * (Y - scenario.f(bx)) - ty * (X - bx);
    const double offset = cross > 0 ? -best : best;
    if (k >= 60) {
      metrics->max_offset_error = std::max(metrics->max_offset_error, std::fabs(offset - 0.8));
    }
  }
  metrics->final_x = X;
}

/// Runs the scenario and checks the REFACTOR_PLAN.md section 7.4 thresholds.
void checkClosedLoop(const Scenario& scenario, ClosedLoopMetrics* metrics) {
  runClosedLoop(scenario, metrics);
  if (testing::Test::HasFatalFailure()) {
    return;
  }
  EXPECT_LE(metrics->max_offset_error, 0.15);
  EXPECT_GE(metrics->final_x, scenario.min_final_x);
  EXPECT_LE(metrics->failed_qp_solves, 0.05 * metrics->qp_solves);
  testing::Test::RecordProperty("max_offset_error", mpcc_test::formatDouble(metrics->max_offset_error));
  testing::Test::RecordProperty("final_local_x", mpcc_test::formatDouble(metrics->final_x));
  testing::Test::RecordProperty("failed_qp_solves", std::to_string(metrics->failed_qp_solves) +
                                                        "/" + std::to_string(metrics->qp_solves));
  testing::Test::RecordProperty("phiw_range", mpcc_test::formatDouble(metrics->min_phiw) + " " +
                                                  mpcc_test::formatDouble(metrics->max_phiw));
}

TEST(MpccControllerClosedLoop, S1StraightLine) {
  ClosedLoopMetrics metrics;
  checkClosedLoop({straightCurb, 0.0, -1.2, 0.0, 0.0, 300, 10.0}, &metrics);
}

TEST(MpccControllerClosedLoop, S2Sine) {
  ClosedLoopMetrics metrics;
  checkClosedLoop({sineCurb, 0.0, -1.1, 0.1, 0.0, 400, 15.0}, &metrics);
}

// B4 regression: with the former odometry direction flip, a yaw near -2 rad
// made every QP fail.
TEST(MpccControllerClosedLoop, S3RotatedSine) {
  ClosedLoopMetrics metrics;
  checkClosedLoop({sineCurb, 0.0, -1.1, 0.1, -2.0, 400, 15.0}, &metrics);
}

// The fed yaw crosses +-pi (State::unwrap, unwrapInitialGuess and the heading cost).
TEST(MpccControllerClosedLoop, S4StraightLineAcrossPi) {
  ClosedLoopMetrics metrics;
  checkClosedLoop({straightCurb, 0.0, -0.5, -0.2, M_PI, 300, 10.0}, &metrics);
  EXPECT_GT(metrics.max_phiw, 3.0);
  EXPECT_LT(metrics.min_phiw, -3.0);
}

}  // namespace
