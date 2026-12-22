#include "curb_detection_ros/core/bezier.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/QR>

namespace curb_detection {

namespace {

/// Number of chords that approximate the arc length of a curve. Over the few
/// metres of a crop window the error is far below a millimetre.
constexpr int kArcLengthSteps = 200;

/// Share of the interval by which the last sample may lie beyond the end of the
/// curve: the length of a curve through float points is not an exact multiple.
constexpr double kEndTolerance = 1e-3;

/// Bernstein polynomials of degree 3 at t.
Eigen::RowVector4d bernstein(double t) {
  const double u = 1.0 - t;
  return {u * u * u, 3.0 * t * u * u, 3.0 * t * t * u, t * t * t};
}

/// Indices of the points in the order along their principal axis, towards growing x.
std::vector<Eigen::Index> orderAlongPrincipalAxis(const Eigen::Matrix2Xd& points) {
  const Eigen::Matrix2Xd centred = points.colwise() - points.rowwise().mean();
  // The eigenvalues are in increasing order.
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(centred * centred.transpose());
  Eigen::Vector2d axis = solver.eigenvectors().col(1);
  if (axis.x() < 0.0) {
    axis = -axis;
  }
  const Eigen::RowVectorXd along = axis.transpose() * centred;
  std::vector<Eigen::Index> order(static_cast<std::size_t>(points.cols()));
  std::iota(order.begin(), order.end(), Eigen::Index{0});
  std::stable_sort(order.begin(), order.end(),
                   [&along](Eigen::Index a, Eigen::Index b) { return along(a) < along(b); });
  return order;
}

}  // namespace

Eigen::Vector2d CubicBezier::at(double t) const { return control * bernstein(t).transpose(); }

std::optional<CubicBezier> fitCubicBezier(const Eigen::Matrix2Xf& points) {
  const Eigen::Index count = points.cols();
  if (count < CubicBezier::kControlPoints || !points.allFinite()) {
    return std::nullopt;
  }
  const Eigen::Matrix2Xd input = points.cast<double>();
  Eigen::Matrix2Xd ordered(2, count);
  Eigen::Index next = 0;
  for (const Eigen::Index index : orderAlongPrincipalAxis(input)) {
    ordered.col(next++) = input.col(index);
  }

  Eigen::VectorXd chord(count);
  chord(0) = 0.0;
  for (Eigen::Index i = 1; i < count; ++i) {
    chord(i) = chord(i - 1) + (ordered.col(i) - ordered.col(i - 1)).norm();
  }
  const double length = chord(count - 1);
  if (!(length > 0.0)) {
    return std::nullopt;
  }

  Eigen::MatrixX4d basis(count, CubicBezier::kControlPoints);
  for (Eigen::Index i = 0; i < count; ++i) {
    basis.row(i) = bernstein(chord(i) / length);
  }
  const Eigen::ColPivHouseholderQR<Eigen::MatrixX4d> qr(basis);
  // Points at fewer than four different positions leave the curve undetermined.
  if (qr.rank() < CubicBezier::kControlPoints) {
    return std::nullopt;
  }
  const Eigen::Matrix<double, CubicBezier::kControlPoints, 2> solution =
      qr.solve(ordered.transpose());
  CubicBezier curve;
  curve.control = solution.transpose();
  return curve;
}

Eigen::Matrix2Xf sampleBezier(const CubicBezier& curve, float interval) {
  if (!(interval > 0.f)) {
    return Eigen::Matrix2Xf(2, 0);
  }
  // Arc length at the parameters k / kArcLengthSteps.
  std::array<double, kArcLengthSteps + 1> arc{};
  Eigen::Vector2d previous = curve.at(0.0);
  for (int k = 1; k <= kArcLengthSteps; ++k) {
    const Eigen::Vector2d point = curve.at(static_cast<double>(k) / kArcLengthSteps);
    arc[static_cast<std::size_t>(k)] =
        arc[static_cast<std::size_t>(k - 1)] + (point - previous).norm();
    previous = point;
  }

  const double step = interval;
  const auto intervals = static_cast<Eigen::Index>(std::floor(arc.back() / step + kEndTolerance));
  Eigen::Matrix2Xf samples(2, intervals + 1);
  std::size_t k = 1;  // arc[k - 1] <= distance <= arc[k]
  for (Eigen::Index i = 0; i <= intervals; ++i) {
    const double distance = std::min(static_cast<double>(i) * step, arc.back());
    while (k + 1 < arc.size() && arc[k] < distance) {
      ++k;
    }
    const double span = arc[k] - arc[k - 1];
    const double part = span > 0.0 ? (distance - arc[k - 1]) / span : 0.0;
    const double t = (static_cast<double>(k - 1) + part) / kArcLengthSteps;
    samples.col(i) = curve.at(t).cast<float>();
  }
  return samples;
}

}  // namespace curb_detection
