#pragma once

#include <optional>

#include <Eigen/Core>

/**
 * @file
 * @brief Least-squares fit and sampling of a planar cubic Bezier curve.
 *
 * Point sets are 2xN matrices (row 0 = x, row 1 = y).
 */

namespace curb_detection {

/**
 * @brief Planar cubic Bezier curve
 *        B(t) = (1-t)^3 P0 + 3 t (1-t)^2 P1 + 3 t^2 (1-t) P2 + t^3 P3, t in [0, 1].
 */
struct CubicBezier {
  /// Number of control points, and the smallest number of points that define a curve.
  static constexpr int kControlPoints = 4;

  /// Control points P0 .. P3 as columns.
  Eigen::Matrix<double, 2, kControlPoints> control =
      Eigen::Matrix<double, 2, kControlPoints>::Zero();

  /// Point B(t).
  Eigen::Vector2d at(double t) const;
};

/**
 * @brief Fits a cubic Bezier curve to unordered points of a curb.
 *
 * The points are ordered along their principal axis, taken in the direction of
 * growing x. Point i gets the parameter t_i = chord length from the first point
 * to point i / total chord length, and the four control points minimize
 * sum |B(t_i) - p_i|^2. None of the control points is fixed, so the ends of the
 * curve are fitted like the rest of it and do not run through the first and the
 * last point.
 *
 * @param points 2xN points.
 * @return The curve from the first to the last point; std::nullopt if there are
 *         fewer than CubicBezier::kControlPoints points at different positions or
 *         a coordinate is not finite.
 */
std::optional<CubicBezier> fitCubicBezier(const Eigen::Matrix2Xf& points);

/**
 * @brief Samples a curve at equal distances along it.
 *
 * The samples lie at the arc lengths 0, interval, 2 * interval, ... up to the
 * length of the curve. The end of the curve is a sample only if the length is a
 * multiple of @p interval (within a thousandth of @p interval).
 *
 * @param curve    Curve.
 * @param interval Distance between neighbouring samples [m].
 * @return 2xM samples, at least one; 2x0 if @p interval is not > 0 (including NaN).
 */
Eigen::Matrix2Xf sampleBezier(const CubicBezier& curve, float interval);

}  // namespace curb_detection
