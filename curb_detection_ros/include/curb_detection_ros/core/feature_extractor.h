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
 * @brief The curb cells.
 *
 * @param grid Classified grid.
 * @return The cells with is_curb set, in row-major order: cell = position and
 *         position = map_cell_centre of the crop cell.
 */
std::vector<CurbPoint> collectCurbPoints(const CropGrid& grid);

/**
 * @brief Removes the points of the far-edge band, keeping the order of the others.
 *
 * The band is a number of rows of the crop grid: with x_max the largest cell.x of
 * @p points, a point p is removed if double(p.cell.x) > double(x_max) - margin (the
 * comparison is done in double).
 *
 * @param points Points, modified in place; an empty vector is left unchanged.
 * @param margin Width of the band [m].
 */
void removeFarEdgePoints(std::vector<CurbPoint>& points, double margin);

/// CurbPoint::cell of every point, in the given order.
std::vector<Eigen::Vector2f> cellCentres(const std::vector<CurbPoint>& points);

/// CurbPoint::position of every point, in the given order.
std::vector<Eigen::Vector2f> positions(const std::vector<CurbPoint>& points);

}  // namespace curb_detection
