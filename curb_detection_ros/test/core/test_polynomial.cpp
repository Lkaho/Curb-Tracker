#include "curb_detection_ros/core/polynomial.h"
#include "curb_detection_ros/core/types.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

namespace {

using curb_detection::evalPolynomial;
using curb_detection::fitPolynomial;
using curb_detection::fitPolynomialRobust;
using curb_detection::samplePolynomial;
using curb_detection::toMatrix;
using curb_detection::toPointVector;
using Coeffs = std::vector<double>;

/// Evaluates a polynomial (highest power first) in double precision.
double evalDouble(const Coeffs& c, double x) {
  const int n = static_cast<int>(c.size()) - 1;
  double y = 0.0;
  for (int j = 0; j <= n; ++j) {
    y += c[static_cast<std::size_t>(j)] * std::pow(x, n - j);
  }
  return y;
}

Eigen::VectorXf toVectorXf(const Coeffs& c) {
  Eigen::VectorXf v(static_cast<Eigen::Index>(c.size()));
  for (std::size_t i = 0; i < c.size(); ++i) {
    v(static_cast<Eigen::Index>(i)) = static_cast<float>(c[i]);
  }
  return v;
}

/// Largest |estimate(i) - truth[i]|.
double maxCoeffError(const Eigen::VectorXf& estimate, const Coeffs& truth) {
  EXPECT_EQ(estimate.size(), static_cast<Eigen::Index>(truth.size()));
  double err = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    const double value = estimate(static_cast<Eigen::Index>(i));
    err = std::max(err, std::abs(value - truth[i]));
  }
  return err;
}

/// Points (x, poly(x)) for the given x values; x and y are computed in double and stored as float.
Eigen::Matrix2Xf makePoints(const Coeffs& truth, const std::vector<double>& xs) {
  Eigen::Matrix2Xf points(2, static_cast<Eigen::Index>(xs.size()));
  for (std::size_t k = 0; k < xs.size(); ++k) {
    points(0, static_cast<Eigen::Index>(k)) = static_cast<float>(xs[k]);
    points(1, static_cast<Eigen::Index>(k)) = static_cast<float>(evalDouble(truth, xs[k]));
  }
  return points;
}

/// x = begin + spacing * k for k = 0..count-1, computed in double.
std::vector<double> linspace(double begin, double spacing, int count) {
  std::vector<double> xs;
  for (int k = 0; k < count; ++k) {
    xs.push_back(begin + spacing * k);
  }
  return xs;
}

const Coeffs kTruthOrder1 = {0.5, -1.0};
const Coeffs kTruthOrder2 = {-0.2, 0.3, 1.0};
const Coeffs kTruthOrder3 = {0.1, -0.2, 0.3, 1.0};

const Coeffs& truthForOrder(int order) {
  switch (order) {
    case 1:
      return kTruthOrder1;
    case 2:
      return kTruthOrder2;
    default:
      return kTruthOrder3;
  }
}

// ---------------------------------------------------------------------------
// Point-set conversions

TEST(PointConversion, RoundTrip) {
  const std::vector<Eigen::Vector2f> points = {{1.0f, 2.0f}, {-3.5f, 4.25f}, {0.0f, -1.0f}};
  const Eigen::Matrix2Xf matrix = toMatrix(points);
  ASSERT_EQ(matrix.rows(), 2);
  ASSERT_EQ(matrix.cols(), 3);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto col = static_cast<Eigen::Index>(i);
    EXPECT_EQ(matrix(0, col), points[i].x());
    EXPECT_EQ(matrix(1, col), points[i].y());
  }
  const std::vector<Eigen::Vector2f> back = toPointVector(matrix);
  ASSERT_EQ(back.size(), points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    EXPECT_EQ(back[i].x(), points[i].x());
    EXPECT_EQ(back[i].y(), points[i].y());
  }
}

TEST(PointConversion, MatrixColumnsBecomePoints) {
  Eigen::Matrix2Xf matrix(2, 2);
  matrix << 1.0f, 2.0f,
            3.0f, 4.0f;
  const std::vector<Eigen::Vector2f> points = toPointVector(matrix);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_EQ(points[0].x(), 1.0f);
  EXPECT_EQ(points[0].y(), 3.0f);
  EXPECT_EQ(points[1].x(), 2.0f);
  EXPECT_EQ(points[1].y(), 4.0f);
}

TEST(PointConversion, EmptyInput) {
  const Eigen::Matrix2Xf matrix = toMatrix(std::vector<Eigen::Vector2f>());
  EXPECT_EQ(matrix.rows(), 2);
  EXPECT_EQ(matrix.cols(), 0);
  EXPECT_TRUE(toPointVector(Eigen::Matrix2Xf(2, 0)).empty());
}

// ---------------------------------------------------------------------------
// evalPolynomial

TEST(EvalPolynomial, NonIntegerX) {
  const Eigen::VectorXf c = toVectorXf(kTruthOrder3);
  for (const double x : {0.5, -1.25}) {
    // Horner form of 0.1 x^3 - 0.2 x^2 + 0.3 x + 1.0.
    const double expected = ((0.1 * x - 0.2) * x + 0.3) * x + 1.0;
    EXPECT_NEAR(evalPolynomial(c, static_cast<float>(x)), expected, 1e-6) << "x = " << x;
  }
  EXPECT_NEAR(evalPolynomial(c, 0.5f), 1.1125, 1e-6);
  EXPECT_NEAR(evalPolynomial(c, -1.25f), 0.1171875, 1e-6);
}

TEST(EvalPolynomial, ConstantAndEmpty) {
  Eigen::VectorXf constant(1);
  constant << 2.5f;
  EXPECT_EQ(evalPolynomial(constant, 3.7f), 2.5f);
  EXPECT_EQ(evalPolynomial(Eigen::VectorXf(), 3.7f), 0.0f);
}

// ---------------------------------------------------------------------------
// fitPolynomial

TEST(FitPolynomial, RecoversKnownCoefficients) {
  const std::vector<double> xs = linspace(-2.0, 0.2, 21);  // x in [-2, 2]
  for (int order = 1; order <= 3; ++order) {
    const Coeffs& truth = truthForOrder(order);
    const std::optional<Eigen::VectorXf> fit = fitPolynomial(makePoints(truth, xs), order);
    ASSERT_TRUE(fit.has_value()) << "order " << order;
    ASSERT_EQ(fit->size(), order + 1);
    EXPECT_LT(maxCoeffError(*fit, truth), 1e-4) << "order " << order;
  }
}

// B2 regression: every point is used, so exactly order + 1 points are
// interpolated (the former code ignored the first and the last point).
TEST(FitPolynomial, InterpolatesExactlyOrderPlusOnePoints) {
  const std::vector<double> all_xs = {-1.5, -0.5, 0.75, 2.0};
  for (int order = 0; order <= 3; ++order) {
    const Coeffs truth = order == 0 ? Coeffs{1.25} : truthForOrder(order);
    const std::vector<double> xs(all_xs.begin(), all_xs.begin() + order + 1);
    const Eigen::Matrix2Xf points = makePoints(truth, xs);
    const std::optional<Eigen::VectorXf> fit = fitPolynomial(points, order);
    ASSERT_TRUE(fit.has_value()) << "order " << order;
    ASSERT_EQ(fit->size(), order + 1);
    for (Eigen::Index i = 0; i < points.cols(); ++i) {
      EXPECT_NEAR(evalPolynomial(*fit, points(0, i)), points(1, i), 1e-4)
          << "order " << order << ", point " << i;
    }
    EXPECT_LT(maxCoeffError(*fit, truth), 1e-4) << "order " << order;
  }
}

TEST(FitPolynomial, ReturnsNulloptForInvalidInput) {
  const Eigen::Matrix2Xf three_points = makePoints(kTruthOrder2, {0.0, 1.0, 2.0});
  EXPECT_FALSE(fitPolynomial(three_points.leftCols(2), 2).has_value());  // too few points
  EXPECT_FALSE(fitPolynomial(three_points, 3).has_value());              // too few points
  EXPECT_FALSE(fitPolynomial(three_points, -1).has_value());             // order < 0
  EXPECT_FALSE(fitPolynomial(Eigen::Matrix2Xf(2, 0), 0).has_value());    // empty input
  EXPECT_FALSE(fitPolynomial(Eigen::Matrix2Xf(2, 0), 2).has_value());    // empty input
}

// ---------------------------------------------------------------------------
// fitPolynomialRobust

/// 41 points x_k = -2 + 0.1 k (k = 0..40) on the truth polynomial.
Eigen::Matrix2Xf makeRobustData(const Coeffs& truth) {
  return makePoints(truth, linspace(-2.0, 0.1, 41));
}

// B3 regression: the parameter block holds all order + 1 coefficients.
TEST(FitPolynomialRobust, RecoversExactDataOrders2And3) {
  for (int order = 2; order <= 3; ++order) {
    const Coeffs& truth = truthForOrder(order);
    const std::optional<Eigen::VectorXf> fit =
        fitPolynomialRobust(makeRobustData(truth), order, Eigen::Vector2d(0.0, 0.0), 0.5);
    ASSERT_TRUE(fit.has_value()) << "order " << order;
    ASSERT_EQ(fit->size(), order + 1);
    EXPECT_LT(maxCoeffError(*fit, truth), 1e-4) << "order " << order;
  }
}

TEST(FitPolynomialRobust, SuppressesSingleOutlierOrders2And3) {
  for (int order = 2; order <= 3; ++order) {
    const Coeffs& truth = truthForOrder(order);
    Eigen::Matrix2Xf points = makeRobustData(truth);
    points(1, 25) += 2.0f;
    const std::optional<Eigen::VectorXf> robust =
        fitPolynomialRobust(points, order, Eigen::Vector2d(0.0, 0.0), 0.5);
    const std::optional<Eigen::VectorXf> least_squares = fitPolynomial(points, order);
    ASSERT_TRUE(robust.has_value()) << "order " << order;
    ASSERT_TRUE(least_squares.has_value()) << "order " << order;
    const double robust_err = maxCoeffError(*robust, truth);
    const double ls_err = maxCoeffError(*least_squares, truth);
    EXPECT_LT(robust_err, 2e-2) << "order " << order;
    EXPECT_LT(robust_err, 0.25 * ls_err) << "order " << order << ", LS error " << ls_err;
  }
}

TEST(FitPolynomialRobust, ReturnsNulloptForInvalidInput) {
  const Eigen::Matrix2Xf points = makeRobustData(kTruthOrder2);
  const Eigen::Vector2d origin(0.0, 0.0);
  EXPECT_FALSE(fitPolynomialRobust(points.leftCols(2), 2, origin, 0.5).has_value());
  EXPECT_FALSE(fitPolynomialRobust(Eigen::Matrix2Xf(2, 0), 2, origin, 0.5).has_value());
  EXPECT_FALSE(fitPolynomialRobust(points, -1, origin, 0.5).has_value());
  EXPECT_FALSE(fitPolynomialRobust(points, 2, origin, 0.0).has_value());
  EXPECT_FALSE(fitPolynomialRobust(points, 2, origin, -0.5).has_value());
  EXPECT_FALSE(
      fitPolynomialRobust(points, 2, origin, std::numeric_limits<double>::quiet_NaN()).has_value());
}

// B4: a weight origin on a data point still gives finite coefficients. On exact
// data the least-squares initial value is already the answer, so this case alone
// cannot tell a clamped weight from an infinite one; see the next test.
TEST(FitPolynomialRobust, WeightOriginOnDataPointIsFinite) {
  Eigen::Matrix2Xf points(2, 5);
  points << 0.0f, 1.0f, 2.0f, 3.0f, 4.0f,
            1.0f, 2.0f, 3.0f, 4.0f, 5.0f;
  const std::optional<Eigen::VectorXf> fit =
      fitPolynomialRobust(points, 1, Eigen::Vector2d(2.0, 3.0), 0.5);
  ASSERT_TRUE(fit.has_value());
  ASSERT_EQ(fit->size(), 2);
  for (Eigen::Index i = 0; i < fit->size(); ++i) {
    EXPECT_TRUE(std::isfinite((*fit)(i))) << "coefficient " << i;
  }
  EXPECT_NEAR((*fit)(0), 1.0f, 1e-4);
  EXPECT_NEAR((*fit)(1), 1.0f, 1e-4);
}

// B4 regression: the point at the weight origin gets the large but finite weight
// 1 / 1e-6, so the solver runs and pins the curve to that point. With an infinite
// weight the solver would reject the initial evaluation and return the
// least-squares initial value (0.94, 1.18), p(2) = 3.06, unchanged.
TEST(FitPolynomialRobust, WeightOriginOnDataPointPinsCurve) {
  Eigen::Matrix2Xf points(2, 5);
  points << 0.0f, 1.0f, 2.0f, 3.0f, 4.0f,
            1.3f, 2.0f, 3.0f, 4.0f, 5.0f;
  const std::optional<Eigen::VectorXf> fit =
      fitPolynomialRobust(points, 1, Eigen::Vector2d(2.0, 3.0), 0.5);
  const std::optional<Eigen::VectorXf> least_squares = fitPolynomial(points, 1);
  ASSERT_TRUE(fit.has_value());
  ASSERT_TRUE(least_squares.has_value());
  ASSERT_EQ(fit->size(), 2);
  for (Eigen::Index i = 0; i < fit->size(); ++i) {
    EXPECT_TRUE(std::isfinite((*fit)(i))) << "coefficient " << i;
  }
  EXPECT_NEAR(evalPolynomial(*fit, 2.0f), 3.0f, 1e-3);
  EXPECT_GT((*fit - *least_squares).cwiseAbs().maxCoeff(), 1e-2);
}

// ---------------------------------------------------------------------------
// samplePolynomial

TEST(SamplePolynomial, ExactStepIncludesEndPoint) {
  const Eigen::VectorXf c = toVectorXf(kTruthOrder3);
  const Eigen::Matrix2Xf samples = samplePolynomial(c, 0.0f, 1.0f, 0.25f);
  ASSERT_EQ(samples.rows(), 2);
  ASSERT_EQ(samples.cols(), 5);
  for (Eigen::Index i = 0; i < samples.cols(); ++i) {
    const float x = 0.25f * static_cast<float>(i);
    EXPECT_EQ(samples(0, i), x);
    EXPECT_EQ(samples(1, i), evalPolynomial(c, x));
  }
}

TEST(SamplePolynomial, UsesFloatAccumulation) {
  const Eigen::VectorXf c = toVectorXf(kTruthOrder2);
  const float step = 0.1f;
  const Eigen::Matrix2Xf samples = samplePolynomial(c, 0.0f, 1.0f, step);
  // Ten accumulated steps of 0.1f exceed 1.0f, so x = 1 is not sampled.
  ASSERT_EQ(samples.cols(), 10);
  float x = 0.0f;
  for (Eigen::Index i = 0; i < samples.cols(); ++i) {
    EXPECT_EQ(samples(0, i), x) << "sample " << i;
    EXPECT_EQ(samples(1, i), evalPolynomial(c, x)) << "sample " << i;
    x += step;
  }
  EXPECT_GT(x, 1.0f);
  EXPECT_EQ(samples(0, 9), 0.900000095f);
}

TEST(SamplePolynomial, InvalidStepOrRangeGivesNoSamples) {
  const Eigen::VectorXf c = toVectorXf(kTruthOrder2);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(samplePolynomial(c, 0.0f, 1.0f, 0.0f).cols(), 0);
  EXPECT_EQ(samplePolynomial(c, 0.0f, 1.0f, -0.1f).cols(), 0);
  EXPECT_EQ(samplePolynomial(c, 0.0f, 1.0f, nan).cols(), 0);
  EXPECT_EQ(samplePolynomial(c, 1.0f, 0.0f, 0.1f).cols(), 0);
  EXPECT_EQ(samplePolynomial(c, nan, 1.0f, 0.1f).cols(), 0);
  EXPECT_EQ(samplePolynomial(c, 0.0f, nan, 0.1f).cols(), 0);
  EXPECT_EQ(samplePolynomial(c, 0.0f, 1.0f, nan).rows(), 2);
}

TEST(SamplePolynomial, StopsWhenStepCannotAdvance) {
  const Eigen::VectorXf c = toVectorXf(kTruthOrder1);
  // The float spacing at 1e8 is 8, so 1e8f + 0.25f == 1e8f.
  const Eigen::Matrix2Xf samples = samplePolynomial(c, 1e8f, 1e8f + 64.0f, 0.25f);
  ASSERT_EQ(samples.cols(), 1);
  EXPECT_EQ(samples(0, 0), 1e8f);
  const float inf = std::numeric_limits<float>::infinity();
  EXPECT_EQ(samplePolynomial(c, -inf, 0.0f, 1.0f).cols(), 1);
}

}  // namespace
