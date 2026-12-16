#include "curb_detection_ros/core/polynomial.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/QR>
#include <ceres/ceres.h>

#include "curb_detection_ros/core/types.h"

namespace curb_detection {
namespace {

/// Weighted residual w * (y - poly(x)) of one point; the single parameter
/// block holds the n_ polynomial coefficients, highest power first.
struct PolynomialResidual {
  PolynomialResidual(double x, double y, double w, int n) : x_(x), y_(y), w_(w), n_(n) {}

  template <typename T>
  bool operator()(T const* const* params, T* residual) const {
    const T* c = params[0];
    T value(0.0);
    for (int i = 0; i < n_; ++i) {
      value += c[i] * std::pow(x_, static_cast<double>(n_ - 1 - i));
    }
    residual[0] = T(w_) * (T(y_) - value);
    return true;
  }

  double x_;
  double y_;
  double w_;
  int n_;
};

}  // namespace

float evalPolynomial(const Eigen::VectorXf& coeffs, float x) {
  const int n = static_cast<int>(coeffs.size()) - 1;
  float y = 0;
  for (int j = 0; j <= n; ++j) {
    y += coeffs(j) * std::pow(x, n - j);
  }
  return y;
}

std::optional<Eigen::VectorXf> fitPolynomial(const Eigen::Matrix2Xf& points, int order) {
  if (order < 0 || points.cols() < static_cast<Eigen::Index>(order) + 1) {
    return std::nullopt;
  }
  const Eigen::Index num_points = points.cols();
  Eigen::MatrixXf A(num_points, order + 1);
  Eigen::VectorXf b(num_points);
  for (Eigen::Index i = 0; i < num_points; ++i) {
    double base = 1;
    for (int j = 0; j <= order; ++j) {
      A(i, order - j) = static_cast<float>(base);
      base *= points(0, i);
    }
    b(i) = points(1, i);
  }
  return Eigen::VectorXf(A.colPivHouseholderQr().solve(b));
}

std::optional<Eigen::VectorXf> fitPolynomialRobust(const Eigen::Matrix2Xf& points, int order,
                                                   const Eigen::Vector2d& weight_origin,
                                                   double cauchy_loss_scale) {
  if (!(cauchy_loss_scale > 0)) {
    return std::nullopt;
  }
  const std::optional<Eigen::VectorXf> init = fitPolynomial(points, order);
  if (!init) {
    return std::nullopt;
  }
  std::vector<double> coeffs(init->data(), init->data() + init->size());

  ceres::Problem problem;
  for (Eigen::Index i = 0; i < points.cols(); ++i) {
    const Eigen::Vector2d pt(points(0, i), points(1, i));
    const double w = 1.0 / std::max((weight_origin - pt).norm(), 1e-6);
    auto* cost = new ceres::DynamicAutoDiffCostFunction<PolynomialResidual, 4>(
        new PolynomialResidual(pt.x(), pt.y(), w, order + 1));
    cost->AddParameterBlock(order + 1);
    cost->SetNumResiduals(1);
    problem.AddResidualBlock(cost, new ceres::CauchyLoss(cauchy_loss_scale), coeffs.data());
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.minimizer_progress_to_stdout = false;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  Eigen::VectorXf result(order + 1);
  for (int i = 0; i <= order; ++i) {
    result(i) = static_cast<float>(coeffs[static_cast<std::size_t>(i)]);
  }
  return result;
}

Eigen::Matrix2Xf samplePolynomial(const Eigen::VectorXf& coeffs, float x_begin, float x_end,
                                  float step) {
  if (!(step > 0)) {
    return Eigen::Matrix2Xf(2, 0);
  }
  std::vector<Eigen::Vector2f> samples;
  for (float x = x_begin; x <= x_end;) {
    samples.emplace_back(x, evalPolynomial(coeffs, x));
    const float next = x + step;
    // Stop if step is below the float resolution at x (the loop would not advance).
    if (!(next > x)) {
      break;
    }
    x = next;
  }
  return toMatrix(samples);
}

}  // namespace curb_detection
