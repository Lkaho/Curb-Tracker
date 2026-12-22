#include "mpc_controller/core/arc_spline.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>

namespace mpcc {
namespace detail {

void PlanarSpline::fit(const std::vector<double>& knots,
                       const std::vector<Eigen::Vector2d>& points) {
  assert(knots.size() == points.size() && knots.size() >= 3);
  const std::size_t last = knots.size() - 1;

  std::vector<double> width(last);
  std::vector<Eigen::Vector2d> slope(last);
  for (std::size_t i = 0; i < last; ++i) {
    width[i] = knots[i + 1] - knots[i];
    assert(width[i] > 0.0);
    slope[i] = (points[i + 1] - points[i]) / width[i];
  }

  // The first derivative is continuous at the inner knots if the second
  // derivatives m satisfy
  //   w[i-1] m[i-1] + 2 (w[i-1] + w[i]) m[i] + w[i] m[i+1] = 6 (slope[i] - slope[i-1]),
  // with m = 0 at both ends. Forward elimination leaves m[i] + ratio[i] m[i+1] = m[i]'.
  std::vector<Eigen::Vector2d> second(last + 1, Eigen::Vector2d::Zero());
  std::vector<double> ratio(last, 0.0);
  for (std::size_t i = 1; i < last; ++i) {
    const double pivot = 2.0 * (width[i - 1] + width[i]) - width[i - 1] * ratio[i - 1];
    ratio[i] = width[i] / pivot;
    second[i] = (6.0 * (slope[i] - slope[i - 1]) - width[i - 1] * second[i - 1]) / pivot;
  }
  for (std::size_t i = last - 1; i > 0; --i) {
    second[i] -= ratio[i] * second[i + 1];
  }

  knots_.resize(last + 1);
  for (std::size_t i = 0; i < last; ++i) {
    knots_[i] = {knots[i], points[i],
                 slope[i] - width[i] / 6.0 * (2.0 * second[i] + second[i + 1]), second[i],
                 (second[i + 1] - second[i]) / width[i]};
  }
  const Eigen::Vector2d end_tangent =
      slope[last - 1] + width[last - 1] / 6.0 * (second[last - 1] + 2.0 * second[last]);
  knots_[last] = {knots[last], points[last], end_tangent, Eigen::Vector2d::Zero(),
                  Eigen::Vector2d::Zero()};
}

Eigen::Vector2d PlanarSpline::evaluate(const double t, const int order) const {
  assert(!empty());
  assert(order >= 0 && order <= 2);
  auto knot = std::upper_bound(knots_.begin(), knots_.end(), t,
                               [](double value, const Knot& k) { return value < k.t; });
  if (knot != knots_.begin()) --knot;

  const double d = t - knot->t;
  switch (order) {
    case 0:
      return knot->position +
             d * (knot->first + d / 2.0 * (knot->second + d / 3.0 * knot->third));
    case 1:
      return knot->first + d * (knot->second + d / 2.0 * knot->third);
    default:
      return knot->second + d * knot->third;
  }
}

bool PlanarSpline::empty() const { return knots_.empty(); }

}  // namespace detail

bool ArcSpline::setWayPoints(const std::vector<double>& x_waypoints,
                             const std::vector<double>& y_waypoints) {
  // Reject invalid input before any member is modified.
  if (x_waypoints.size() != y_waypoints.size() || x_waypoints.size() < 3) {
    return false;
  }
  for (size_t i = 0; i < x_waypoints.size(); ++i) {
    if (!std::isfinite(x_waypoints[i]) || !std::isfinite(y_waypoints[i])) {
      return false;
    }
  }

  // Interpolate the waypoints over their index t.
  std::vector<double> t_list;
  std::vector<Eigen::Vector2d> waypoints;
  for (size_t i = 0; i < x_waypoints.size(); ++i) {
    t_list.push_back(static_cast<double>(i));
    waypoints.emplace_back(x_waypoints[i], y_waypoints[i]);
  }
  detail::PlanarSpline over_index;
  over_index.fit(t_list, waypoints);

  // Approximate the arc length on a grid of t (trapezoidal rule).
  double res = 1e-2;
  std::vector<double> sL = {0.0};
  std::vector<Eigen::Vector2d> pL = {over_index.evaluate(0.0, 0)};
  double last_s = 0;
  for (double t = res; t < t_list.back(); t += res) {
    double left_arc = res * over_index.evaluate(t - res, 1).norm();
    double right_arc = res * over_index.evaluate(t, 1).norm();
    last_s += (left_arc + right_arc) / 2;
    sL.push_back(last_s);
    pL.push_back(over_index.evaluate(t, 0));
  }

  // The arc-length table must be finite and strictly increasing, otherwise
  // the spline over s is undefined (e.g. all waypoints coincide).
  if (sL.size() < 3) {
    return false;
  }
  for (size_t i = 0; i < sL.size(); ++i) {
    if (!std::isfinite(sL[i]) || !pL[i].allFinite()) {
      return false;
    }
    if (i > 0 && !(sL[i] > sL[i - 1])) {
      return false;
    }
  }

  spline_.fit(sL, pL);
  arcL_ = sL.back();
  return true;
}

Eigen::Vector2d ArcSpline::operator()(double s, int n /* =0 */) const {
  return spline_.evaluate(s, n);
}

double ArcSpline::findS(const Eigen::Vector2d& p) const {
  // TODO a more efficient and accurate method
  double min_dist = (operator()(0.0) - p).norm();
  double min_s = 0.0;
  for (double s = 0.0; s < arcL_; s += 0.01) {
    double dist = (operator()(s) - p).norm();
    if (dist < min_dist) {
      min_s = s;
      min_dist = dist;
    }
  }
  return min_s;
}

double ArcSpline::length() const {
  return arcL_;
}

bool ArcSpline::empty() const {
  return spline_.empty();
}

}  // namespace mpcc
