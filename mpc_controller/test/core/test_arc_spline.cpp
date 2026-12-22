// Tests of mpcc::ArcSpline: characterization ("golden") values of the original
// spline (docs/REFACTOR_PLAN.md, Appendix B) and input validation of
// setWayPoints (invalid waypoints are rejected with false and leave the
// previously fitted path untouched).

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/arc_spline.h"

#include "test_utils.h"

namespace {

using mpcc_test::expectNearRel;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

/// Fits the Appendix B track.
class ArcSplineGolden : public ::testing::Test {
 protected:
  void SetUp() override {
    const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
    ASSERT_TRUE(track_.setWayPoints(waypoints.x, waypoints.y));
  }

  mpcc::ArcSpline track_;
};

TEST_F(ArcSplineGolden, ArcSplineLength) {
  expectNearRel(track_.length(), 6.0460927339945369, "length");
}

TEST_F(ArcSplineGolden, ArcSplineEvaluation) {
  struct Sample {
    const char* name;
    double s;
    int n;
    double x;
    double y;
  };
  const double length = track_.length();
  const Sample samples[] = {
      {"0", 0.0, 0, -2, -0.28232123669751769},
      {"0", 0.0, 1, 0.99220014202407925, 0.12465497594679116},
      {"0", 0.0, 2, 0, 0},
      {"1.234", 1.234, 0, -0.77734628387290017, -0.11554784948033701},
      {"1.234", 1.234, 1, 0.98951842927043021, 0.14440664758862895},
      {"1.234", 1.234, 2, -0.0014576221208257689, 0.0099880723172270508},
      {"3.5", 3.5, 0, 1.4647354356856521, 0.21270760056656923},
      {"3.5", 3.5, 1, 0.99091140217460794, 0.13451614917796892},
      {"3.5", 3.5, 2, 0.002505902405889663, -0.018459697564169923},
      {"L-0.01", length - 0.01, 0, 3.9875164267788321, 0.46530314383759913},
      {"L-0.01", length - 0.01, 1, 0.99835678053435395, 0.057303807825634712},
      {"L-0.01", length - 0.01, 2, 0.00014752872467333291, -0.0025702685552457223},
      {"L+0.5", length + 0.5, 0, 4.4966788227068406, 0.4945204564757511},
      {"L+0.5", length + 0.5, 1, 0.99835764541320648, 0.057288737857015957},
      {"L+0.5", length + 0.5, 2, 0, 0},
      {"-0.3", -0.3, 0, -2.2975961599500163, -0.32022620629671783},
      {"-0.3", -0.3, 1, 0.99156131545200699, 0.12973974409841937},
      {"-0.3", -0.3, 2, 0.0042588438138147543, -0.033898454344188131},
  };
  for (const Sample& sample : samples) {
    const Eigen::Vector2d point = track_(sample.s, sample.n);
    const std::string label =
        std::string("track(") + sample.name + "," + std::to_string(sample.n) + ")";
    expectNearRel(point(0), sample.x, label + ".x");
    expectNearRel(point(1), sample.y, label + ".y");
  }
}

TEST_F(ArcSplineGolden, ArcSplineProjection) {
  expectNearRel(track_.findS(Eigen::Vector2d(0, -0.8)), 1.9000000000000015, "findS(0,-0.8)");
  expectNearRel(track_.findS(Eigen::Vector2d(1.0, 0.5)), 3.0799999999999783, "findS(1,0.5)");
  expectNearRel(track_.findS(Eigen::Vector2d(3.9, 0.0)), 5.9199999999999182, "findS(3.9,0)");
}

/// One evaluation track(s, n) of a fitted spline.
struct Evaluation {
  double s;
  int n;
  double x;
  double y;
};

/// One projection findS(p) of a fitted spline, p = (px, py).
struct Projection {
  double px;
  double py;
  double s;
};

/// length(), track(s, n) inside and outside [0, length()] and findS of a fitted spline.
struct SplineSnapshot {
  double arc_length;
  std::vector<Evaluation> evaluations;
  std::vector<Projection> projections;
};

SplineSnapshot takeSnapshot(const mpcc::ArcSpline& spline) {
  SplineSnapshot snapshot;
  snapshot.arc_length = spline.length();
  const double length = snapshot.arc_length;
  for (const double s : {-0.5, 0.0, 0.37, 0.5 * length, length - 0.01, length, length + 0.7}) {
    for (int n = 0; n <= 2; ++n) {
      const Eigen::Vector2d point = spline(s, n);
      snapshot.evaluations.push_back({s, n, point(0), point(1)});
    }
  }
  const double points[][2] = {{0.0, -0.8}, {1.0, 0.5}, {3.9, 0.0}};
  for (const auto& point : points) {
    snapshot.projections.push_back(
        {point[0], point[1], spline.findS(Eigen::Vector2d(point[0], point[1]))});
  }
  return snapshot;
}

std::uint64_t bitsOf(double value) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

/// Expects @p actual to be bitwise identical to @p expected.
void expectBitwiseEqual(double actual, double expected, const std::string& label) {
  EXPECT_EQ(bitsOf(actual), bitsOf(expected))
      << label << ": actual " << mpcc_test::formatDouble(actual) << ", expected "
      << mpcc_test::formatDouble(expected);
}

/// Expects length(), every track(s, n) and every findS(p) of @p before to be bitwise unchanged.
void expectUnchanged(const mpcc::ArcSpline& spline, const SplineSnapshot& before) {
  expectBitwiseEqual(spline.length(), before.arc_length, "length");
  for (const Evaluation& evaluation : before.evaluations) {
    const Eigen::Vector2d point = spline(evaluation.s, evaluation.n);
    const std::string label = "track(" + mpcc_test::formatDouble(evaluation.s) + "," +
                              std::to_string(evaluation.n) + ")";
    expectBitwiseEqual(point(0), evaluation.x, label + ".x");
    expectBitwiseEqual(point(1), evaluation.y, label + ".y");
  }
  for (const Projection& projection : before.projections) {
    const std::string label = "findS(" + mpcc_test::formatDouble(projection.px) + "," +
                              mpcc_test::formatDouble(projection.py) + ")";
    expectBitwiseEqual(spline.findS(Eigen::Vector2d(projection.px, projection.py)), projection.s,
                       label);
  }
}

TEST(ArcSplineValidation, RejectsInvalidWaypointsAndKeepsPreviousPath) {
  struct InvalidInput {
    const char* name;
    std::vector<double> x;
    std::vector<double> y;
  };
  const std::vector<InvalidInput> invalid_inputs = {
      {"0 points", {}, {}},
      {"1 point", {1.0}, {2.0}},
      {"2 points", {0.0, 1.0}, {0.0, 0.5}},
      {"size mismatch", {0.0, 1.0, 2.0, 3.0, 4.0}, {0.0, 0.1, 0.2, 0.3}},
      {"NaN in x", {0.0, 1.0, kNaN, 3.0, 4.0}, {0.0, 0.1, 0.2, 0.3, 0.4}},
      {"Inf in y", {0.0, 1.0, 2.0, 3.0, 4.0}, {0.0, 0.1, kInf, 0.3, 0.4}},
      {"5 identical points", {1.5, 1.5, 1.5, 1.5, 1.5}, {-0.5, -0.5, -0.5, -0.5, -0.5}},
  };

  mpcc::ArcSpline spline;
  const mpcc_test::Waypoints valid = mpcc_test::goldenTrackWaypoints();
  ASSERT_TRUE(spline.setWayPoints(valid.x, valid.y));
  const SplineSnapshot before = takeSnapshot(spline);

  for (const InvalidInput& input : invalid_inputs) {
    SCOPED_TRACE(input.name);
    EXPECT_FALSE(spline.setWayPoints(input.x, input.y));
    EXPECT_FALSE(spline.empty());
    expectUnchanged(spline, before);
  }
}

TEST(ArcSplineValidation, AcceptsGoldenTrack) {
  const mpcc_test::Waypoints waypoints = mpcc_test::goldenTrackWaypoints();
  mpcc::ArcSpline spline;
  ASSERT_TRUE(spline.setWayPoints(waypoints.x, waypoints.y));
  EXPECT_TRUE(std::isfinite(spline.length()));
  EXPECT_GT(spline.length(), 0.0);
  const Eigen::Vector2d start = spline(0.0, 0);
  EXPECT_EQ(start(0), waypoints.x.front());
  EXPECT_EQ(start(1), waypoints.y.front());
}

TEST(ArcSplineValidation, AcceptsThreePoints) {
  const std::vector<double> x = {0.0, 1.0, 2.0};
  const std::vector<double> y = {0.0, 0.2, 0.0};
  mpcc::ArcSpline spline;
  ASSERT_TRUE(spline.setWayPoints(x, y));
  EXPECT_TRUE(std::isfinite(spline.length()));
  EXPECT_GT(spline.length(), 0.0);
  const Eigen::Vector2d start = spline(0.0, 0);
  EXPECT_EQ(start(0), 0.0);
  EXPECT_EQ(start(1), 0.0);
}

TEST(ArcSplineValidation, AcceptsNewPathAfterRejection) {
  const mpcc_test::Waypoints golden = mpcc_test::goldenTrackWaypoints();
  mpcc::ArcSpline spline;
  ASSERT_TRUE(spline.setWayPoints(golden.x, golden.y));
  const double golden_length = spline.length();
  EXPECT_FALSE(spline.setWayPoints({1.0, 1.0, 1.0}, {2.0, 2.0, 2.0}));

  ASSERT_TRUE(spline.setWayPoints({0.0, 1.0, 2.0}, {0.0, 0.2, 0.0}));
  EXPECT_NE(spline.length(), golden_length);
  const Eigen::Vector2d start = spline(0.0, 0);
  EXPECT_EQ(start(0), 0.0);
  EXPECT_EQ(start(1), 0.0);
}

TEST(ArcSplineValidation, EmptyUntilFirstAcceptedPath) {
  mpcc::ArcSpline spline;
  EXPECT_TRUE(spline.empty());
  EXPECT_EQ(spline.length(), 0.0);

  EXPECT_FALSE(spline.setWayPoints({0.0, 1.0}, {0.0, 0.5}));
  EXPECT_TRUE(spline.empty());
  EXPECT_EQ(spline.length(), 0.0);

  ASSERT_TRUE(spline.setWayPoints({0.0, 1.0, 2.0}, {0.0, 0.2, 0.0}));
  EXPECT_FALSE(spline.empty());
  EXPECT_GT(spline.length(), 0.0);
}

}  // namespace
