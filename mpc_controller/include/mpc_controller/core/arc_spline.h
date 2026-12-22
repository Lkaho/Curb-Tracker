#pragma once

#include <vector>

#include <Eigen/Core>

namespace mpcc {
namespace detail {

// Natural cubic spline through points of the plane: twice continuously
// differentiable, without curvature at both ends.
class PlanarSpline {
 public:
  // Fits the spline through points[i] at knots[i]. Requires one point per knot,
  // at least 3 knots and strictly increasing knots.
  void fit(const std::vector<double>& knots, const std::vector<Eigen::Vector2d>& points);
  // Position (order = 0) or its first (order = 1) or second (order = 2)
  // derivative at t. The first cubic continues before the first knot, the end
  // tangent after the last one. Requires !empty().
  Eigen::Vector2d evaluate(double t, int order) const;
  // True until the first fit().
  bool empty() const;

 private:
  // State of the curve at a knot; the third derivative holds up to the next one.
  struct Knot {
    double t;
    Eigen::Vector2d position;
    Eigen::Vector2d first;
    Eigen::Vector2d second;
    Eigen::Vector2d third;
  };
  std::vector<Knot> knots_;
};

}  // namespace detail

class ArcSpline {
 private:
  double arcL_ = 0.0;
  detail::PlanarSpline spline_;  // over the arc length

 public:
  ArcSpline(){};
  ~ArcSpline(){};
  // Fits the arc-length parameterised spline through the waypoints.
  // Returns false and leaves the spline unchanged if the two vectors differ
  // in size, hold fewer than 3 points, contain a non-finite value, or if the
  // resulting arc-length table is non-finite or not strictly increasing
  // (e.g. all points coincide). Returns true once the new path is in use.
  bool setWayPoints(const std::vector<double>& x_waypoints,
                    const std::vector<double>& y_waypoints);
  // Position (n = 0) or its first (n = 1) or second (n = 2) derivative with
  // respect to the arc length s. Requires !empty().
  Eigen::Vector2d operator()(double s, int n = 0) const;
  // Arc length of the point of the path closest to p (brute-force search with
  // a 0.01 step over the whole path). Requires !empty().
  double findS(const Eigen::Vector2d& p) const;
  // Arc length of the path, 0 while empty().
  double length() const;
  // True until the first successful setWayPoints().
  bool empty() const;
};

}  // namespace mpcc
