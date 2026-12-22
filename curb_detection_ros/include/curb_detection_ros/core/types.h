#pragma once

#include <vector>

#include <Eigen/Core>

namespace curb_detection {

/**
 * @brief One cell of the crop grid.
 */
struct CropCell {
  /// Cell centre in the base frame [m] (x forward, y left).
  Eigen::Vector2f position = Eigen::Vector2f::Zero();
  /// Centre of the map cell under the cell centre, in the base frame [m].
  Eigen::Vector2f map_cell_centre = Eigen::Vector2f::Zero();
  /// Processed (binarized and median-filtered) height of that map cell [m].
  float height = 0.f;
  /// True if the cell is classified as a curb cell.
  bool is_curb = false;
};

/**
 * @brief A curb cell of the crop grid, as two points in the base frame [m].
 *
 * The crop grid moves with the vehicle and the map does not, so @c cell is
 * quantized relative to the vehicle and @c position relative to the map: while
 * the vehicle moves by less than a cell, @c cell stays where it is in the base
 * frame, and @c position stays where it is in the map frame. @c cell is for the
 * steps that count cells of the regular grid (clustering, the far-edge band,
 * the range of a fit); the curb is where @c position is.
 */
struct CurbPoint {
  /// CropCell::position: centre of the crop cell.
  Eigen::Vector2f cell = Eigen::Vector2f::Zero();
  /// CropCell::map_cell_centre: centre of the map cell under it.
  Eigen::Vector2f position = Eigen::Vector2f::Zero();
};

/**
 * @brief Dense rows x cols grid of CropCell, stored row-major (index = row * cols + col).
 */
class CropGrid {
 public:
  /// Creates an empty 0x0 grid.
  CropGrid() = default;

  /**
   * @brief Creates a rows x cols grid of value-initialized cells.
   *
   * @pre rows >= 0 and cols >= 0.
   */
  CropGrid(int rows, int cols)
      : rows_(rows), cols_(cols), cells_(static_cast<Size>(rows) * static_cast<Size>(cols)) {}

  /// Number of rows.
  int rows() const { return rows_; }

  /// Number of columns.
  int cols() const { return cols_; }

  /**
   * @brief Cell at (@p row, @p col).
   *
   * @pre 0 <= row < rows() and 0 <= col < cols(); no bounds check is done.
   */
  CropCell& at(int row, int col) { return cells_[index(row, col)]; }

  /// @copydoc at(int, int)
  const CropCell& at(int row, int col) const { return cells_[index(row, col)]; }

  /// All cells in row-major order.
  const std::vector<CropCell>& cells() const { return cells_; }

 private:
  using Size = std::vector<CropCell>::size_type;

  Size index(int row, int col) const {
    return static_cast<Size>(row) * static_cast<Size>(cols_) + static_cast<Size>(col);
  }

  int rows_ = 0;
  int cols_ = 0;
  std::vector<CropCell> cells_;
};

/**
 * @brief Converts a point vector into a 2xN matrix.
 *
 * Column i of the result is points[i] (row 0 = x, row 1 = y).
 *
 * @param points Input points.
 * @return 2xN matrix; an empty input gives a 2x0 matrix.
 */
Eigen::Matrix2Xf toMatrix(const std::vector<Eigen::Vector2f>& points);

/**
 * @brief Converts a 2xN matrix into a point vector.
 *
 * Element i of the result is column i of @p points.
 *
 * @param points 2xN matrix (row 0 = x, row 1 = y).
 * @return N points; a 2x0 input gives an empty vector.
 */
std::vector<Eigen::Vector2f> toPointVector(const Eigen::Matrix2Xf& points);

}  // namespace curb_detection
