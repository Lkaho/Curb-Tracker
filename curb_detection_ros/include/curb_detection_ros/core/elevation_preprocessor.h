#pragma once

#include <optional>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>

#include "curb_detection_ros/core/config.h"
#include "curb_detection_ros/core/types.h"

/**
 * @file
 * @brief Elevation map preprocessing: transformation of the heights into the
 *        base frame, estimation of the ground height, binarization, median
 *        filtering and cropping into a base-frame grid.
 *
 * An unknown height is NaN, as in the grid map messages.
 *
 * Preconditions of every function taking a grid_map::GridMap:
 * - the map uses the default start index (GridMap::convertToDefaultStartIndex());
 * - the elevation matrices passed alongside the map have the map's size.
 */

namespace curb_detection {

/**
 * @brief Transforms the height of every map cell into the base frame.
 *
 * For cell (i, j) with map-frame centre (x, y) the result is the z component
 * of T_base_map * (x, y, elevation(i, j), 1), computed in float. Only the
 * height changes: the cells stay on the map grid. An unknown height stays unknown.
 *
 * @param map        Map providing the cell positions.
 * @param elevation  Map-frame heights [m], same size as the map.
 * @param T_base_map Transform from the map frame to the base frame.
 * @return Base-frame heights [m], same size as @p elevation.
 */
Eigen::MatrixXf transformElevationToBase(const grid_map::GridMap& map,
                                         const Eigen::MatrixXf& elevation,
                                         const Eigen::Matrix4f& T_base_map);

/**
 * @brief Height of the ground in one elevation map (base frame).
 */
struct GroundEstimate {
  /// Mean height of the ground cells [m].
  float height = 0.f;
  /// Standard deviation of their heights [m].
  float deviation = 0.f;
  /// Number of ground cells.
  int cells = 0;
};

/**
 * @brief Estimates the height of the ground in front of the vehicle.
 *
 * Follows Sec. III-B1 of the paper: every row of the grid is searched from the
 * column of the vehicle (cols / 2) to both sides, and the cells before the first
 * one whose height differs from the ground by more than @p max_step are ground.
 * The estimate is the mean and the standard deviation (eq. 4) over the ground
 * cells of all rows.
 *
 * "The ground" of the comparison is the mean of the ground cells already found in
 * this row and direction, so that a slope across the road does not end the
 * search. The search of a row starts from the cell in the column of the vehicle.
 * That start is compared with the start of the previous row (rows are taken from
 * the vehicle outwards; the first one is compared with the median start of the
 * nearer half of the rows), and a row whose start is more than @p max_step away
 * is left out: the curb or an obstacle covers the column of the vehicle there. A
 * row with an unknown start uses the start of the previous row. Unknown cells
 * are skipped.
 *
 * @param grid     Crop grid with the heights in the base frame, NaN where unknown.
 * @param max_step Largest height difference of the ground [m].
 * @return The estimate; std::nullopt if the column of the vehicle has no known cell
 *         in the nearer half of the rows (including an empty grid).
 */
std::optional<GroundEstimate> estimateGround(const CropGrid& grid, float max_step);

/**
 * @brief Binarizes heights: ground.height for the ground, ground.height + max_step
 *        for everything that is higher or lower.
 *
 * A cell is ground if its height differs from ground.height by less than 3 standard
 * deviations (eq. 5 of the paper); an unknown cell stays unknown, so that the border
 * of the mapped area is no edge. The limit of 3 standard deviations
 * is kept between 0.03 m, because the deviation of a flat road is below the noise of
 * the map, and @p max_step, the height that is not ground by definition. The value of
 * the other cells only has to differ from the ground (the paper takes
 * 0.1 * ground.height, which does not if the ground is at height 0).
 *
 * @param elevation Base-frame heights, modified in place.
 * @param ground    Estimate of the ground.
 * @param max_step  Largest height difference of the ground [m].
 */
void binarizeHeights(Eigen::MatrixXf& elevation, const GroundEstimate& ground, float max_step);

/**
 * @brief 2D median filter over the whole matrix.
 *
 * The window has radius kernel_size / 2 and is clipped at the borders; the
 * values are read from an unfiltered copy. The result is the element
 * values[values.size() / 2] of the sorted window values, i.e. the upper median
 * when a clipped window has an even number of cells. Only known values (not NaN)
 * count; an unknown cell gets a value if more than half of its window is known (a
 * hole of the map) and stays unknown otherwise.
 *
 * @param elevation   Heights, modified in place.
 * @param kernel_size Window side length; values < 1 leave @p elevation unchanged.
 */
void medianFilter(Eigen::MatrixXf& elevation, int kernel_size);

/**
 * @brief Samples the heights under a base-frame crop window into a grid.
 *
 * With res = map.getResolution(), the grid has rows = int((crop.x_up + crop.x_low) / res)
 * and cols = int(crop.y / res). Cell (i, j) is centred at
 * x = -(i + 0.5) * res + crop.x_up, y = -(j + 0.5) * res + crop.y / 2 in the base
 * frame (row 0 is the far edge, column 0 the left edge). Its height is the value of
 * @p elevation_local at the map cell containing T_base_map^-1 * (x, y, 0, 1), and
 * is_curb is false.
 *
 * map_cell_centre is the centre of that map cell, as the point (x', y') with
 * T_base_map^-1 * (x', y', 0, 1) over it: the point of the base-frame plane z = 0
 * that the curb detector's two-dimensional points stand for. It differs from
 * (x, y) by less than a cell and, unlike (x, y), does not move in the map frame
 * when the vehicle moves.
 *
 * @param map             Map used to find the cell indices.
 * @param elevation_local Heights to sample, same size as the map.
 * @param T_base_map      Transform from the map frame to the base frame.
 * @param crop            Crop window.
 * @param grid            Output grid; replaced by a new grid of the computed size
 *                        unless the resolution or the size is invalid.
 * @return False if the resolution is not > 0, a computed size is negative, a cell
 *         centre lies outside the map (@p grid is then incomplete) or the base-frame
 *         plane z = 0 is vertical in the map frame; true otherwise, including for an
 *         empty grid.
 */
bool cropToBaseGrid(const grid_map::GridMap& map, const Eigen::MatrixXf& elevation_local,
                    const Eigen::Matrix4f& T_base_map, const CropConfig& crop, CropGrid& grid);

/**
 * @brief Turns an elevation map into a binarized, filtered base-frame crop grid.
 *
 * process() transforms the heights into the base frame (transformElevationToBase()),
 * crops them with cropToBaseGrid(), estimates the ground in the crop
 * (estimateGround()), binarizes the heights (binarizeHeights()), median-filters
 * them (medianFilter()) and crops the result.
 *
 * The ground is estimated from every map anew, so the threshold follows the road.
 * The only parameter of the estimate is the wheel diameter of the vehicle: the
 * largest step of the ground is 0.3 times the diameter, the step that the vehicle
 * can drive over.
 */
class ElevationPreprocessor {
 public:
  /// Result of process().
  enum class Status {
    kOk,                 ///< Output complete.
    kCropFailed,         ///< cropToBaseGrid() failed.
    kGroundUnavailable,  ///< estimateGround() found no known cell ahead of the vehicle.
  };

  /// Products of process().
  struct Output {
    /// Base-frame heights from transformElevationToBase(), before binarization.
    Eigen::MatrixXf elevation_local;
    /// Ground of this map; empty unless process() returned Status::kOk.
    std::optional<GroundEstimate> ground;
    /// Binarized, filtered crop grid; valid only if process() returned Status::kOk.
    CropGrid crop_grid;
  };

  /**
   * @brief Creates a preprocessor.
   *
   * @param config Parameters.
   */
  explicit ElevationPreprocessor(PreprocessConfig config);

  /**
   * @brief Processes one elevation map.
   *
   * @pre The map has the layer config.elevation_layer.
   *
   * @param map        Elevation map; unknown heights are NaN.
   * @param T_base_map Transform from the map frame to the base frame.
   * @param output     Output; output.elevation_local is always filled, also when
   *                   a failure status is returned.
   * @return Status::kOk on success, otherwise the failure reason.
   */
  Status process(const grid_map::GridMap& map, const Eigen::Matrix4f& T_base_map,
                 Output& output) const;

  /// Parameters.
  const PreprocessConfig& config() const;

 private:
  PreprocessConfig config_;
};

}  // namespace curb_detection
