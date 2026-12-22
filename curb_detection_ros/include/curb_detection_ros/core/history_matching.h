#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "curb_detection_ros/core/dbscan.h"

/**
 * @file
 * @brief Comparison of the clusters of a frame with the curb tracked so far.
 */

namespace curb_detection {

/**
 * @brief Chamfer distance of two point sets over their common x range.
 *
 * Both sets are curb points in the base frame, where the curb runs along x.
 * They are compared only where both have points along x: with
 * x_low = max(smallest x of a, smallest x of b) and
 * x_high = min(largest x of a, largest x of b), a' and b' are the points of a
 * and of b with x in [x_low, x_high]. The distance is
 *
 *   (mean over a' of the distance to the nearest point of b'
 *    + mean over b' of the distance to the nearest point of a') / 2
 *
 * in the unit of the points (distances, not squared distances), so it reads as
 * the mean offset between the two sets.
 *
 * The restriction to the common range is what makes a new frame comparable
 * with the tracks: the frame reaches further ahead than the tracks and the
 * tracks further back than the crop window, and those parts have no
 * counterpart in the other set although nothing contradicts them.
 *
 * @param a          First set.
 * @param b          Second set.
 * @param min_points Least number of points that a' and b' each need.
 * @return The distance, or std::nullopt if a' or b' has fewer than
 *         @p min_points points or no point at all (also for sets that do not
 *         overlap along x).
 */
std::optional<float> chamferDistance(const std::vector<Eigen::Vector2f>& a,
                                     const std::vector<Eigen::Vector2f>& b,
                                     std::size_t min_points);

/// Result of selectClusterNearHistory().
struct HistorySelection {
  /// Index into DbscanResult::clusters of the selected cluster; empty if there is none.
  std::optional<std::size_t> cluster;
  /// chamferDistance() between the selected cluster and the history [m]; empty
  /// if there is no selected cluster or the two cannot be compared.
  std::optional<float> distance;
  /// Number of clusters of at least min_points points that the history rejected.
  std::size_t rejected = 0;
};

/**
 * @brief Selects the cluster of a frame with the help of the curb tracked so far.
 *
 * Only clusters of at least @p min_points points are considered. With the
 * chamferDistance() of a cluster to @p history (same @p min_points), a
 * cluster is
 * - rejected if the distance is available and not less than @p max_distance:
 *   where both have points along x, the cluster lies beside the tracked curb,
 *   as the far edge of the curb or an object on the road does;
 * - confirmed if the distance is available and less than @p max_distance;
 * - unconfirmed if there is no distance: the cluster lies ahead of or behind
 *   the tracked part, as the curb behind a gap does, and the history says
 *   nothing about it.
 *
 * The selected cluster is the largest of the confirmed clusters and of the
 * unconfirmed clusters that have more points than every rejected cluster: a
 * cluster that the history cannot check is taken on trust only if nothing as
 * large contradicts the history. Among equally large clusters a confirmed
 * one wins over an unconfirmed one, then the smaller distance, then the
 * earlier cluster.
 *
 * Unlike selectDominantCluster(), the number of noise points plays no role.
 *
 * @param points       Points that were clustered.
 * @param result       Clusters of @p points; every index must be < points.size().
 * @param history      Points of the curb tracked so far, in the frame of @p points.
 * @param max_distance Chamfer distance from which a cluster is rejected; with
 *                     NaN or a value <= 0 every cluster with a distance is rejected.
 * @param min_points   Least size of a cluster and of both sets of the comparison.
 * @return The selection; HistorySelection::cluster is empty if no cluster has
 *         @p min_points points (then HistorySelection::rejected is 0) or none
 *         of them can be selected.
 */
HistorySelection selectClusterNearHistory(const std::vector<Eigen::Vector2f>& points,
                                          const DbscanResult& result,
                                          const std::vector<Eigen::Vector2f>& history,
                                          float max_distance, std::size_t min_points);

}  // namespace curb_detection
