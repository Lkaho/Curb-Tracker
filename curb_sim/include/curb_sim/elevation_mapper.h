#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>

/**
 * @file
 * @brief ROS-independent elevation map of the simulation: a robot-centric
 * GridMap that fuses LiDAR scans.
 *
 * It stands in for elevation_mapping, which curb_detection_ros was used with
 * on the real vehicle, and produces what the curb detector reads: a GridMap in
 * the odometry frame with an "elevation" layer, published with the default
 * start index.
 */

namespace curb_sim {

/// Configuration of ElevationMapper.
struct ElevationMapperConfig {
  std::string layer = "elevation";  ///< name of the height layer
  double length_x = 10.0;           ///< map size along x [m], > 0
  double length_y = 10.0;           ///< map size along y [m], > 0
  double resolution = 0.1;          ///< cell size [m], > 0
  /// Points with a height outside [min_height, max_height] (map frame) are dropped [m].
  double min_height = -1.0;
  double max_height = 1.5;
  /// Weight of a new scan in the fused height (exponential moving average), in (0, 1].
  double fusion_weight = 0.5;
  /// Widest gap between measured cells that is filled in the exported map [cells], >= 0.
  int max_hole_size = 4;
};

/// Returns one message per broken rule of @p config (empty when valid).
std::vector<std::string> validate(const ElevationMapperConfig& config);

/**
 * @brief Fuses scans into a GridMap that moves with the robot.
 *
 * Every scan contributes the highest point per cell (so a cell on a curb edge
 * takes the curb height); a cell that already has a height takes the
 * exponential moving average with weight fusion_weight. Cells that enter the
 * map when it moves are empty (NaN).
 */
class ElevationMapper {
 public:
  /// @p config must be valid (see validate()). The map starts centred at (0, 0).
  ElevationMapper(const ElevationMapperConfig& config, const std::string& frame_id);

  /**
   * @brief Moves the map so that its centre is as close to @p centre as whole
   * cells allow (GridMap::move); the data stays where it is in the map frame.
   */
  void moveTo(const grid_map::Position& centre);

  /**
   * @brief Adds one scan; @p points are in the map frame.
   * @return the number of points that fell inside the map and the height
   * limits (non-finite points are dropped).
   */
  std::size_t addScan(const std::vector<Eigen::Vector3f>& points);

  /**
   * @brief Copy of the map to publish: default start index (storage index ==
   * logical index, which the curb detector's reference cell relies on) and
   * small holes filled, see fillHoles().
   */
  grid_map::GridMap exportMap() const;

  /// The fused map, without hole filling.
  const grid_map::GridMap& map() const { return map_; }

 private:
  ElevationMapperConfig config_;
  grid_map::GridMap map_;
};

/**
 * @brief Fills the empty (NaN) cells of @p data that lie in a gap of at most
 * @p max_gap cells between two measured cells of their row, their column or one
 * of their diagonals, with the lower one of these two cells (of the shortest
 * gap if there are several).
 *
 * The lower one, because the LiDAR misses a cell when something higher hides
 * it: the top of a curb must not grow over the road. The border of the mapped
 * area stays where it is.
 *
 * Neighbours are taken in matrix index space, so the map must have the
 * default start index.
 */
void fillHoles(Eigen::MatrixXf& data, int max_gap);

}  // namespace curb_sim
