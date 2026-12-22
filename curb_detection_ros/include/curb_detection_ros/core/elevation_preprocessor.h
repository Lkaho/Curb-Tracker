#pragma once

#include <optional>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>

#include "curb_detection_ros/core/config.h"
#include "curb_detection_ros/core/types.h"

/**
 * @file
 * @brief Elevation map preprocessing: NaN cleaning, transformation of the
 *        heights into the base frame, binarization, median filtering and
 *        cropping into a base-frame grid.
 *
 * Preconditions of every function taking a grid_map::GridMap:
 * - the map uses the default start index (GridMap::convertToDefaultStartIndex());
 * - the elevation matrices passed alongside the map have the map's size.
 */

namespace curb_detection {

/**
 * @brief Replaces every NaN (std::isnan) of @p elevation with @p value.
 *
 * @param elevation Heights, modified in place.
 * @param value     Replacement value.
 */
void replaceNaN(Eigen::MatrixXf& elevation, float value = 0.f);

/**
 * @brief Transforms the height of every map cell into the base frame.
 *
 * For cell (i, j) with map-frame centre (x, y) the result is the z component
 * of T_base_map * (x, y, elevation(i, j), 1), computed in float. Only the
 * height changes: the cells stay on the map grid.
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
 * @brief Binarizes heights: e >= threshold ? threshold : low_value.
 *
 * NaN maps to @p low_value because the comparison is false.
 *
 * @param elevation Heights, modified in place.
 * @param threshold Threshold, also the value of the high cells.
 * @param low_value Value of the low cells.
 */
void binarizeHeights(Eigen::MatrixXf& elevation, float threshold, float low_value);

/**
 * @brief 2D median filter over the whole matrix.
 *
 * The window has radius kernel_size / 2 and is clipped at the borders; the
 * values are read from an unfiltered copy. The result is the element
 * values[values.size() / 2] of the sorted window values, i.e. the upper median
 * when a clipped window has an even number of cells.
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
 * @brief Reference heights in the base frame [m].
 */
struct HeightReference {
  /// Height of the curb reference cell.
  float curb = 0.f;
  /// Height of the ground (the map cell under the robot).
  float ground = 0.f;
};

/**
 * @brief Turns an elevation map into a binarized, filtered base-frame crop grid.
 *
 * process() transforms the heights into the base frame (transformElevationToBase()),
 * binarizes them with binarizeHeights() to {threshold, ground} where
 * threshold = float(curb - curb_threshold_offset) (subtraction in double),
 * median-filters them (medianFilter()) and crops them with cropToBaseGrid().
 *
 * Reference heights (plan Q4, Q5, B5):
 * - curb = base-frame height of the map cell (curb_reference_row, curb_reference_col);
 * - ground = base-frame height of the map cell containing the robot position, which is
 *   used as a map-frame position (the odometry frame is assumed to be the map frame, Q4);
 * - they are determined at the first call where both cells exist and are never
 *   updated afterwards, even if a later step of that call fails (Q5);
 * - if the reference cell lies outside the map (e.g. a map smaller than 31x6 cells
 *   with the defaults, B5) or the robot is outside the map, no reference is set and
 *   process() returns Status::kReferenceUnavailable.
 */
class ElevationPreprocessor {
 public:
  /// Result of process().
  enum class Status {
    kOk,                    ///< Output complete.
    kReferenceUnavailable,  ///< No reference heights yet and they cannot be determined.
    kCropFailed,            ///< cropToBaseGrid() failed.
  };

  /// Products of process().
  struct Output {
    /// Base-frame heights from transformElevationToBase(), before binarization.
    Eigen::MatrixXf elevation_local;
    /// Binarized, filtered crop grid; valid only if process() returned Status::kOk.
    CropGrid crop_grid;
  };

  /**
   * @brief Creates a preprocessor without reference heights.
   *
   * @param config Parameters.
   */
  explicit ElevationPreprocessor(PreprocessConfig config);

  /**
   * @brief Processes one elevation map.
   *
   * @pre The map has the layer config.elevation_layer and the layer contains no NaN
   *      (see replaceNaN()).
   *
   * @param map            Elevation map.
   * @param T_base_map     Transform from the map frame to the base frame.
   * @param robot_position Robot position, used as a map-frame position [m].
   * @param output         Output; output.elevation_local is always filled, also when
   *                       a failure status is returned.
   * @return Status::kOk on success, otherwise the failure reason.
   */
  Status process(const grid_map::GridMap& map, const Eigen::Matrix4f& T_base_map,
                 const Eigen::Vector2d& robot_position, Output& output);

  /// Reference heights, or std::nullopt while they are not determined.
  const std::optional<HeightReference>& heightReference() const;

  /// Parameters.
  const PreprocessConfig& config() const;

 private:
  PreprocessConfig config_;
  std::optional<HeightReference> reference_;
};

}  // namespace curb_detection
