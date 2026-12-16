#pragma once

#include <optional>

#include <Eigen/Core>

/**
 * @file
 * @brief Polynomial evaluation, fitting and sampling for 2D curb points.
 *
 * Coefficients are ordered from the highest power to the constant term:
 * y = c[0]*x^n + c[1]*x^(n-1) + ... + c[n], with n = coeffs.size() - 1.
 * Point sets are 2xN matrices (row 0 = x, row 1 = y).
 */

namespace curb_detection {

/**
 * @brief Evaluates the polynomial @p coeffs at @p x.
 *
 * Each term c[j] * x^(n-j) is computed in double (std::pow(float, int)
 * promotes to double) and accumulated into a float sum.
 *
 * @param coeffs Coefficients, highest power first.
 * @param x      Evaluation point.
 * @return The polynomial value; 0 for empty @p coeffs.
 */
float evalPolynomial(const Eigen::VectorXf& coeffs, float x);

/**
 * @brief Least-squares polynomial fit y = p(x) over all points.
 *
 * Solves the Vandermonde system A c = y with a column-pivoting Householder QR.
 * With exactly order + 1 points (distinct x) the fit interpolates them.
 *
 * @param points 2xN points (row 0 = x, row 1 = y).
 * @param order  Polynomial order n (>= 0).
 * @return order + 1 coefficients, highest power first; std::nullopt if
 *         @p order < 0 or there are fewer than order + 1 points.
 */
std::optional<Eigen::VectorXf> fitPolynomial(const Eigen::Matrix2Xf& points, int order);

/**
 * @brief Robust weighted polynomial fit (nonlinear least squares with a Cauchy loss).
 *
 * - Initial value: the least-squares fit of fitPolynomial().
 * - One residual per point p: w * (p.y - poly(p.x)) with
 *   w = 1 / max(|weight_origin - p|, 1e-6), so points close to
 *   @p weight_origin weigh more and a point at the origin gives a finite weight.
 * - Each residual goes through a Cauchy loss with scale @p cauchy_loss_scale.
 * - All order + 1 coefficients form one parameter block; the problem is solved
 *   with the DENSE_QR linear solver and default options otherwise.
 *
 * The solver summary is ignored: the coefficients reached by the solver are
 * returned even if it did not report convergence.
 *
 * @param points            2xN points (row 0 = x, row 1 = y).
 * @param order             Polynomial order n (>= 0).
 * @param weight_origin     Reference position of the distance weights.
 * @param cauchy_loss_scale Scale of the Cauchy loss.
 * @return order + 1 coefficients, highest power first; std::nullopt if
 *         @p cauchy_loss_scale is not > 0 (including NaN) or fitPolynomial()
 *         returns std::nullopt (order < 0 or fewer than order + 1 points).
 */
std::optional<Eigen::VectorXf> fitPolynomialRobust(const Eigen::Matrix2Xf& points, int order,
                                                   const Eigen::Vector2d& weight_origin,
                                                   double cauchy_loss_scale);

/**
 * @brief Samples the polynomial @p coeffs on [x_begin, x_end].
 *
 * Uses float accumulation: x = x_begin, x_begin + step, ... while x <= x_end,
 * so rounding can drop or keep the end point (e.g. 0..1 with step 0.1f gives
 * 10 samples, the last at x = 0.900000095f). Each sample is
 * (x, evalPolynomial(coeffs, x)).
 *
 * The loop stops early if x + step no longer increases x (step below the float
 * resolution at x, e.g. x ~ 1e8 or x = -inf); this guard changes no case that
 * terminates otherwise.
 *
 * @param coeffs  Coefficients, highest power first.
 * @param x_begin First sample position.
 * @param x_end   Last allowed sample position (inclusive).
 * @param step    Sample spacing.
 * @return 2xN samples; 0 columns if @p step is not > 0 (including NaN),
 *         x_begin > x_end, or either bound is NaN.
 */
Eigen::Matrix2Xf samplePolynomial(const Eigen::VectorXf& coeffs, float x_begin, float x_end,
                                  float step);

}  // namespace curb_detection
