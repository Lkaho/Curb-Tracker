#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace curb_detection {

/// Result of runDbscan(): indices into the input point vector.
struct DbscanResult {
  /// One entry per cluster, members in discovery order.
  std::vector<std::vector<std::size_t>> clusters;
  /// Indices of all points that are not in any cluster, ascending.
  std::vector<std::size_t> noise;
};

/**
 * @brief DBSCAN clustering of 2D points (kd-tree radius search).
 *
 * Reproduces SimpleDBSCAN (CallmeNezha/SimpleDBSCAN@80c244f7, kd-tree mode)
 * exactly, including the order of the members inside each cluster:
 * - Neighbours of a point are the other points returned by the kd-tree range
 *   query; the point itself is not counted (excluded by index, so duplicates
 *   of it do count). The kd-tree prunes with a strict per-axis test
 *   (|dx| < radius); this pruning behaviour is kept on purpose.
 * - A point is a core point if it has at least @p min_neighbors neighbours.
 *   Clusters are grown breadth-first from core points.
 * - Only core points are added to a cluster. Border points (within range of a
 *   core point but not core themselves) are reported as noise.
 *
 * If @p points is empty, @p radius is not > 0 (including NaN) or
 * @p min_neighbors is 0, no clusters are returned and every point is noise.
 *
 * @param points        Input points.
 * @param radius        Neighbourhood radius.
 * @param min_neighbors Minimum number of neighbours (self excluded) of a core point.
 * @return Clusters and noise as indices into @p points.
 * @throws std::bad_alloc if the kd-tree cannot be created, filled or queried (allocation failure).
 */
DbscanResult runDbscan(const std::vector<Eigen::Vector2f>& points, float radius,
                       std::size_t min_neighbors);

/**
 * @brief Selects the dominant cluster of a DBSCAN result.
 *
 * A cluster qualifies if its size is >= the number of noise points and >= the
 * size of every earlier qualifying cluster; among equal-sized largest clusters
 * the last one wins.
 *
 * @return Index into result.clusters, or -1 if no cluster qualifies.
 */
int selectDominantCluster(const DbscanResult& result);

/**
 * @brief Returns points[i] for every i in @p indices, in the given order.
 *
 * Every index must be < points.size().
 */
std::vector<Eigen::Vector2f> gatherPoints(const std::vector<Eigen::Vector2f>& points,
                                          const std::vector<std::size_t>& indices);

}  // namespace curb_detection
