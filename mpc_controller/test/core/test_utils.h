#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mpc_controller/core/types.h"

namespace mpcc_test {

/// Creates a new, uniquely named directory below the system temp directory.
inline std::string createTempDir() {
  std::string pattern = (std::filesystem::temp_directory_path() / "mpcc_test_XXXXXX").string();
  if (::mkdtemp(pattern.data()) == nullptr) {
    throw std::runtime_error("cannot create a temporary directory from " + pattern);
  }
  return pattern;
}

/// Temporary directory (createTempDir) that is removed with its content on destruction.
class TempDir {
 public:
  TempDir() : path_(createTempDir()) {}
  ~TempDir() {
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;

  const std::string& path() const { return path_; }

 private:
  std::string path_;
};

/// Writes @p text to the file @p path, replacing any previous content.
inline void writeTextFile(const std::string& path, const std::string& text) {
  std::ofstream out(path);
  out << text;
  out.close();
  if (!out) {
    throw std::runtime_error("cannot write " + path);
  }
}

/// Waypoints of a path, x and y of equal length.
struct Waypoints {
  std::vector<double> x;
  std::vector<double> y;
};

/// Track of REFACTOR_PLAN.md Appendix B: x_i = -2 + 0.25 i, y_i = 0.5 sin(0.3 x_i), i = 0..24.
inline Waypoints goldenTrackWaypoints() {
  Waypoints waypoints;
  for (int i = 0; i <= 24; ++i) {
    const double x = -2.0 + 0.25 * i;
    waypoints.x.push_back(x);
    waypoints.y.push_back(0.5 * std::sin(0.3 * x));
  }
  return waypoints;
}

/// Unit circle, counter-clockwise: x_i = cos(phi_i), y_i = sin(phi_i),
/// phi_i = 2 pi i / 99, i = 0..99 (REFACTOR_PLAN.md section 7.2).
inline Waypoints unitCircleWaypoints() {
  Waypoints waypoints;
  for (int i = 0; i < 100; ++i) {
    const double phi = 2.0 * M_PI * i / 99.0;
    waypoints.x.push_back(std::cos(phi));
    waypoints.y.push_back(std::sin(phi));
  }
  return waypoints;
}

/// Formats @p value with 17 significant digits.
inline std::string formatDouble(double value) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.17g", value);
  return buffer;
}

/// Expects |actual - expected| <= 1e-9 * max(1, |expected|).
inline void expectNearRel(double actual, double expected, const std::string& label = std::string()) {
  const double tolerance = 1e-9 * std::max(1.0, std::fabs(expected));
  EXPECT_LE(std::fabs(actual - expected), tolerance)
      << label << ": actual " << formatDouble(actual) << ", expected " << formatDouble(expected);
}

/// Element-wise expectNearRel after checking that the dimensions match.
template <typename Derived>
void expectNearRel(const Eigen::MatrixBase<Derived>& actual, const Eigen::MatrixXd& expected,
                   const std::string& label = std::string()) {
  ASSERT_EQ(actual.rows(), expected.rows()) << label << ": number of rows";
  ASSERT_EQ(actual.cols(), expected.cols()) << label << ": number of columns";
  for (Eigen::Index i = 0; i < expected.rows(); ++i) {
    for (Eigen::Index j = 0; j < expected.cols(); ++j) {
      expectNearRel(actual(i, j), expected(i, j),
                    label + "(" + std::to_string(i) + "," + std::to_string(j) + ")");
    }
  }
}

/// Builds a rows x cols matrix from @p values listed row by row.
inline Eigen::MatrixXd matrixFromRows(Eigen::Index rows, Eigen::Index cols,
                                      std::initializer_list<double> values) {
  if (static_cast<Eigen::Index>(values.size()) != rows * cols) {
    throw std::invalid_argument("matrixFromRows: expected " + std::to_string(rows * cols) +
                                " values, got " + std::to_string(values.size()));
  }
  Eigen::MatrixXd matrix(rows, cols);
  auto value = values.begin();
  for (Eigen::Index i = 0; i < rows; ++i) {
    for (Eigen::Index j = 0; j < cols; ++j) {
      matrix(i, j) = *value++;
    }
  }
  return matrix;
}

}  // namespace mpcc_test
