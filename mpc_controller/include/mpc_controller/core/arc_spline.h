/*
 * The band_matrix and spline classes in this file (namespace mpcc::detail) are
 * spline.h of tk::spline, https://github.com/ttk592/spline:
 *
 * simple cubic spline interpolation library without external
 * dependencies
 *
 * ---------------------------------------------------------------------
 * Copyright (C) 2011, 2014 Tino Kluge (ttk448 at gmail.com)
 *
 *  This program is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU General Public License
 *  as published by the Free Software Foundation; either version 2
 *  of the License, or (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 * ---------------------------------------------------------------------
 *
 * Changes in this repository: derivatives are part of operator() (2023), split
 * into a header and a source file (2024), moved to namespace mpcc::detail
 * (2026). The class ArcSpline is not part of tk::spline.
 */

#pragma once

#include <vector>

#include <Eigen/Core>

namespace mpcc {
namespace detail {

// band matrix solver
class band_matrix {
 private:
  std::vector<std::vector<double> > m_upper;  // upper band
  std::vector<std::vector<double> > m_lower;  // lower band
 public:
  band_matrix(){};                         // constructor
  band_matrix(int dim, int n_u, int n_l);  // constructor
  ~band_matrix(){};                        // destructor
  void resize(int dim, int n_u, int n_l);  // init with dim,n_u,n_l
  int dim() const;                         // matrix dimension
  int num_upper() const {
    return m_upper.size() - 1;
  }
  int num_lower() const {
    return m_lower.size() - 1;
  }
  // access operator
  double& operator()(int i, int j);       // write
  double operator()(int i, int j) const;  // read
  // we can store an additional diogonal (in m_lower)
  double& saved_diag(int i);
  double saved_diag(int i) const;
  void lu_decompose();
  std::vector<double> r_solve(const std::vector<double>& b) const;
  std::vector<double> l_solve(const std::vector<double>& b) const;
  std::vector<double> lu_solve(const std::vector<double>& b,
                               bool is_lu_decomposed = false);
};

class spline {
 public:
  enum bd_type {
    first_deriv = 1,
    second_deriv = 2
  };

 public:
  std::vector<double> m_x, m_y;  // x,y coordinates of points
  // interpolation parameters
  // f(x) = a*(x-x_i)^3 + b*(x-x_i)^2 + c*(x-x_i) + y_i
  std::vector<double> m_a, m_b, m_c;  // spline coefficients
  double m_b0, m_c0;                  // for left extrapol
  bd_type m_left, m_right;
  double m_left_value, m_right_value;
  bool m_force_linear_extrapolation;

 public:
  // set default boundary condition to be zero curvature at both ends
  spline() : m_left(second_deriv), m_right(second_deriv), m_left_value(0.0), m_right_value(0.0), m_force_linear_extrapolation(false) {
    ;
  }

  // optional, but if called it has to come be before set_points()
  void set_boundary(bd_type left, double left_value,
                    bd_type right, double right_value,
                    bool force_linear_extrapolation = false);
  void set_points(const std::vector<double>& x,
                  const std::vector<double>& y, bool cubic_spline = true);
  // double operator() (double x) const;
  double operator()(double x, int dd = 0) const;
};

}  // namespace detail

class ArcSpline {
 private:
  double arcL_ = 0.0;
  detail::spline xs_, ys_;
  std::vector<double> sL_;
  std::vector<double> xL_;
  std::vector<double> yL_;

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
