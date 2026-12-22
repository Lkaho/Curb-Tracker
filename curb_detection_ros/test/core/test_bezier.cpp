#include "curb_detection_ros/core/bezier.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <vector>

#include <gtest/gtest.h>

namespace {

using curb_detection::CubicBezier;
using curb_detection::fitCubicBezier;
using curb_detection::sampleBezier;

constexpr double kPi = 3.14159265358979323846;

/// Points (x, f(x)) for x = begin + spacing * k, k = 0 .. count - 1.
template <typename F>
Eigen::Matrix2Xf makePoints(int count, double begin, double spacing, F f) {
  Eigen::Matrix2Xf points(2, count);
  for (int k = 0; k < count; ++k) {
    const double x = begin + spacing * k;
    points.col(k) = Eigen::Vector2d(x, f(x)).cast<float>();
  }
  return points;
}

/// @p count points on a circle around (0, @p radius), at equal steps of @p angle [rad]
/// from its lowest point (0, 0).
Eigen::Matrix2Xf makeArc(int count, double radius, double angle) {
  Eigen::Matrix2Xf points(2, count);
  for (int k = 0; k < count; ++k) {
    const double a = angle * k / (count - 1);
    points.col(k) = Eigen::Vector2d(radius * std::sin(a), radius * (1.0 - std::cos(a))).cast<float>();
  }
  return points;
}

// ---------------------------------------------------------------------------
// CubicBezier

TEST(CubicBezier, FollowsItsDefinition) {
  CubicBezier curve;
  curve.control << 0.0, 1.0, 3.0, 4.0,
                   0.0, 2.0, 2.0, -1.0;
  EXPECT_TRUE(curve.at(0.0).isApprox(Eigen::Vector2d(0.0, 0.0)));
  EXPECT_TRUE(curve.at(1.0).isApprox(Eigen::Vector2d(4.0, -1.0)));
  // B(1/2) = (P0 + 3 P1 + 3 P2 + P3) / 8.
  EXPECT_TRUE(curve.at(0.5).isApprox(Eigen::Vector2d(2.0, 11.0 / 8.0)));
}

// ---------------------------------------------------------------------------
// fitCubicBezier

TEST(FitCubicBezier, StraightCurb) {
  const std::optional<CubicBezier> curve =
      fitCubicBezier(makePoints(30, -2.0, 0.1, [](double x) { return 0.2 * x + 1.0; }));
  ASSERT_TRUE(curve.has_value());
  EXPECT_NEAR(curve->at(0.0).x(), -2.0, 1e-5);
  EXPECT_NEAR(curve->at(1.0).x(), 0.9, 1e-5);
  for (int k = 0; k <= 20; ++k) {
    const Eigen::Vector2d p = curve->at(k / 20.0);
    EXPECT_NEAR(p.y(), 0.2 * p.x() + 1.0, 1e-5) << "k = " << k;
  }
}

TEST(FitCubicBezier, ArcOfATightCurb) {
  // A quarter of a circle with a radius of 4 m (6.3 m of curb, longer than the
  // crop window); the largest deviation of the least-squares fit is at its ends.
  const std::optional<CubicBezier> curve = fitCubicBezier(makeArc(60, 4.0, kPi / 2));
  ASSERT_TRUE(curve.has_value());
  for (int k = 0; k <= 50; ++k) {
    const double distance = (curve->at(k / 50.0) - Eigen::Vector2d(0.0, 4.0)).norm();
    EXPECT_NEAR(distance, 4.0, 0.01) << "k = " << k;
  }
}

// An S-curve has a turning point, which a second-order polynomial cannot follow.
TEST(FitCubicBezier, SCurve) {
  const auto curb = [](double x) { return 0.3 * std::sin(x * 2.0 * kPi / 6.0); };
  const std::optional<CubicBezier> curve = fitCubicBezier(makePoints(80, -2.0, 0.05, curb));
  ASSERT_TRUE(curve.has_value());
  for (int k = 0; k <= 50; ++k) {
    const Eigen::Vector2d p = curve->at(k / 50.0);
    EXPECT_NEAR(p.y(), curb(p.x()), 0.01) << "k = " << k;
  }
}

// The curve is a function of the arc length, not of x: a curb across the
// heading of the vehicle is no special case.
TEST(FitCubicBezier, CurbAcrossTheXAxis) {
  Eigen::Matrix2Xf points = makePoints(20, -1.0, 0.1, [](double) { return 1.5; });
  points.row(0).swap(points.row(1));
  const std::optional<CubicBezier> curve = fitCubicBezier(points);
  ASSERT_TRUE(curve.has_value());
  EXPECT_NEAR((curve->at(1.0) - curve->at(0.0)).norm(), 1.9, 1e-5);
  EXPECT_NEAR(curve->at(0.5).x(), 1.5, 1e-5);
}

TEST(FitCubicBezier, OrderOfThePointsDoesNotMatter) {
  const Eigen::Matrix2Xf points = makeArc(25, 6.0, 0.7);
  std::vector<int> order(25);
  for (int k = 0; k < 25; ++k) {
    order[static_cast<std::size_t>(k)] = k;
  }
  std::mt19937 rng(7);
  std::shuffle(order.begin(), order.end(), rng);
  Eigen::Matrix2Xf shuffled(2, 25);
  for (int k = 0; k < 25; ++k) {
    shuffled.col(k) = points.col(order[static_cast<std::size_t>(k)]);
  }
  const std::optional<CubicBezier> expected = fitCubicBezier(points);
  const std::optional<CubicBezier> actual = fitCubicBezier(shuffled);
  ASSERT_TRUE(expected.has_value());
  ASSERT_TRUE(actual.has_value());
  EXPECT_TRUE(actual->control.isApprox(expected->control, 1e-5));
  // From the point behind to the point ahead, whatever the first column is.
  EXPECT_LT(actual->at(0.0).x(), actual->at(1.0).x());
}

// The points of a curb are cells: the fit averages their steps.
TEST(FitCubicBezier, AveragesTheStepsOfTheCells) {
  const auto curb = [](double x) { return 0.08 * x * x + 1.0; };
  const auto cell = [&curb](double x) { return (std::floor(curb(x) / 0.05) + 0.5) * 0.05; };
  const std::optional<CubicBezier> curve = fitCubicBezier(makePoints(80, -2.0, 0.05, cell));
  ASSERT_TRUE(curve.has_value());
  double squares = 0.0;
  for (int k = 0; k <= 50; ++k) {
    const Eigen::Vector2d p = curve->at(k / 50.0);
    squares += std::pow(p.y() - curb(p.x()), 2);
  }
  // The steps alone are 0.05 / sqrt(12) = 0.014 m.
  EXPECT_LT(std::sqrt(squares / 51.0), 0.008);
}

TEST(FitCubicBezier, NeedsFourDifferentPoints) {
  const Eigen::Matrix2Xf four = makePoints(4, 0.0, 1.0, [](double x) { return x * x; });
  const std::optional<CubicBezier> curve = fitCubicBezier(four);
  ASSERT_TRUE(curve.has_value());
  // Four points are interpolated.
  EXPECT_LT((curve->at(0.0) - four.col(0).cast<double>()).norm(), 1e-5);
  EXPECT_LT((curve->at(1.0) - four.col(3).cast<double>()).norm(), 1e-5);

  EXPECT_FALSE(fitCubicBezier(four.leftCols(3)).has_value());
  EXPECT_FALSE(fitCubicBezier(Eigen::Matrix2Xf(2, 0)).has_value());
  // Ten points at one position, and at three positions.
  EXPECT_FALSE(fitCubicBezier(Eigen::Matrix2Xf::Constant(2, 10, 1.f)).has_value());
  Eigen::Matrix2Xf three_positions(2, 9);
  for (int k = 0; k < 9; ++k) {
    three_positions.col(k) = four.col(k % 3);
  }
  EXPECT_FALSE(fitCubicBezier(three_positions).has_value());
}

TEST(FitCubicBezier, NonFinitePointsGiveNoCurve) {
  for (const float bad : {std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity()}) {
    Eigen::Matrix2Xf points = makePoints(10, 0.0, 0.1, [](double) { return 1.0; });
    points(1, 4) = bad;
    EXPECT_FALSE(fitCubicBezier(points).has_value());
  }
}

// ---------------------------------------------------------------------------
// sampleBezier

TEST(SampleBezier, SamplesAreEquallySpacedAlongTheCurve) {
  const std::optional<CubicBezier> curve = fitCubicBezier(makeArc(60, 4.0, 1.2));
  ASSERT_TRUE(curve.has_value());
  const Eigen::Matrix2Xf samples = sampleBezier(*curve, 0.1f);
  // The arc is 4.8 m long, up to the error of the fit.
  ASSERT_GE(samples.cols(), 48);
  ASSERT_LE(samples.cols(), 49);
  EXPECT_LT((samples.col(0).cast<double>() - curve->at(0.0)).norm(), 1e-6);
  for (Eigen::Index k = 1; k < samples.cols(); ++k) {
    EXPECT_NEAR((samples.col(k) - samples.col(k - 1)).norm(), 0.1, 1e-4) << "sample " << k;
  }
}

TEST(SampleBezier, EndOfTheCurveIsASampleIfTheLengthIsAMultiple) {
  const std::optional<CubicBezier> curve =
      fitCubicBezier(makePoints(11, 0.0, 0.1, [](double) { return 1.0; }));
  ASSERT_TRUE(curve.has_value());
  const Eigen::Matrix2Xf tenths = sampleBezier(*curve, 0.1f);
  ASSERT_EQ(tenths.cols(), 11);
  EXPECT_NEAR(tenths(0, 10), 1.0, 1e-5);
  const Eigen::Matrix2Xf coarse = sampleBezier(*curve, 0.3f);
  ASSERT_EQ(coarse.cols(), 4);
  EXPECT_NEAR(coarse(0, 3), 0.9, 1e-5);
}

TEST(SampleBezier, IntervalLongerThanTheCurveGivesTheFirstPoint) {
  const std::optional<CubicBezier> curve =
      fitCubicBezier(makePoints(11, 0.0, 0.1, [](double) { return 1.0; }));
  ASSERT_TRUE(curve.has_value());
  const Eigen::Matrix2Xf samples = sampleBezier(*curve, 5.f);
  ASSERT_EQ(samples.cols(), 1);
  EXPECT_NEAR(samples(0, 0), 0.0, 1e-5);
}

TEST(SampleBezier, InvalidIntervalGivesNoSamples) {
  CubicBezier curve;
  curve.control.row(0) << 0.0, 1.0, 2.0, 3.0;
  for (const float interval : {0.f, -0.1f, std::numeric_limits<float>::quiet_NaN()}) {
    const Eigen::Matrix2Xf samples = sampleBezier(curve, interval);
    EXPECT_EQ(samples.rows(), 2);
    EXPECT_EQ(samples.cols(), 0);
  }
}

}  // namespace
