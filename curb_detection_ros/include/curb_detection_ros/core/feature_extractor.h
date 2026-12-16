#pragma once

#include <vector>

#include <Eigen/Core>

#include "curb_detection_ros/core/types.h"

/**
 * @file
 * @brief Curb feature extraction on a crop grid.
 */

namespace curb_detection {

/**
 * @brief Sets is_curb of every cell from its height and its neighbours' heights.
 *
 * For each cell, the in-grid neighbours are scanned in the order
 * (-1,-1), (-1,0), (-1,1), (0,-1), (0,1), (1,-1), (1,0), (1,1) (row, col offset).
 * The first neighbour whose height differs from the cell's decides: lower -> curb,
 * higher -> not curb. A cell whose in-grid neighbours all have its height is not
 * curb. Only is_curb is written, so the result does not depend on the cell order.
 *
 * On a binarized grid this marks the high cells that have a lower neighbour.
 *
 * @param grid Grid whose is_curb flags are overwritten.
 */
void classifyCurbCells(CropGrid& grid);

/**
 * @brief Positions of the curb cells.
 *
 * @param grid Classified grid.
 * @return Positions of the cells with is_curb set, in row-major order.
 */
std::vector<Eigen::Vector2f> collectCurbPoints(const CropGrid& grid);

/**
 * @brief Removes the points of the far-edge band, keeping the order of the others.
 *
 * With x_max the largest x of @p points, a point p is removed if
 * double(p.x) > double(x_max) - margin (the comparison is done in double).
 *
 * @param points Points, modified in place; an empty vector is left unchanged.
 * @param margin Width of the band [m].
 */
void removeFarEdgePoints(std::vector<Eigen::Vector2f>& points, double margin);

}  // namespace curb_detection
