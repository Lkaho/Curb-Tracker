#pragma once

#include <string>
#include <vector>

/**
 * @file
 * @brief Configuration structs of the core algorithms.
 *
 * Defaults match the node's parameter defaults and the constants of the
 * original implementation.
 */

namespace curb_detection {

/**
 * @brief Crop window in the base frame (x forward, y left).
 *
 * With the map resolution res, the crop grid has
 * rows = int((x_up + x_low) / res) and cols = int(y / res); cell (i, j) is
 * centred at x = x_up - (i + 0.5) * res, y = y / 2 - (j + 0.5) * res.
 */
struct CropConfig {
  /// Extent behind the base origin [m]; the window spans x in [-x_low, x_up].
  double x_low = 0.0;
  /// Extent in front of the base origin [m].
  double x_up = 0.0;
  /// Total width [m], centred on the base x axis (y in [-y/2, y/2]).
  double y = 0.0;
};

/**
 * @brief Parameters of ElevationPreprocessor.
 */
struct PreprocessConfig {
  /// Crop window of the output grid.
  CropConfig crop;
  /// Name of the grid map layer holding the elevation [m].
  std::string elevation_layer = "elevation";
  /// Row index [cell] of the map cell whose base-frame height is the curb reference.
  int curb_reference_row = 30;
  /// Column index [cell] of the map cell whose base-frame height is the curb reference.
  int curb_reference_col = 5;
  /// Binarization threshold = curb reference height - this offset [m].
  double curb_threshold_offset = 0.1;
  /// Side length of the median filter window [cell]; radius = kernel_size / 2.
  int median_kernel_size = 3;
};

/**
 * @brief Parameters of the curb feature extraction.
 */
struct FeatureConfig {
  /// Width of the far-edge band [m]: points with x > x_max - far_edge_margin are removed.
  double far_edge_margin = 0.8;
};

/**
 * @brief Parameters of CurbTracker (temporal curb fusion).
 */
struct TrackerConfig {
  /**
   * @brief Nearest-neighbour association gate [m].
   *
   * A measurement is associated with its nearest track only if their distance
   * is strictly less than this value.
   */
  double distance_threshold = 0.2;
  /**
   * @brief Maximum track age [updates].
   *
   * Tracks with age > max_track_age are erased at the start of an update; the
   * others are aged by one. The age counts the updates since the track was
   * created and is not reset by a match (Q6), so a track survives
   * max_track_age + 1 later updates.
   */
  int max_track_age = 5;
  /// Process noise: Q = process_noise * I4.
  double process_noise = 0.01;
  /**
   * @brief Standard deviation of the measured y [m].
   *
   * R = diag(0, measurement_noise_y^2, 0, 0) and P0 = R: the measured x and the
   * homogeneous z and w entries are fully trusted.
   */
  double measurement_noise_y = 0.04;
  /**
   * @brief Order of the polynomial fitted to the tracks for the y prior of new tracks.
   *
   * CurbDetector ignores this value and overwrites it with FitConfig::order.
   */
  int fit_order = 3;
};

/**
 * @brief Parameters of the DBSCAN clustering of the curb feature points.
 */
struct ClusterConfig {
  /// If false, DBSCAN is skipped and all feature points are kept (B11).
  bool enable = true;
  /// DBSCAN neighbourhood radius [m].
  float radius = 0.2f;
  /// Number of neighbours a core point needs, the point itself excluded.
  int min_points = 100;
  /**
   * @brief Chamfer distance [m] from which a cluster contradicts the curb tracked so far.
   *
   * While the tracker has tracks, a cluster whose chamferDistance() to the
   * tracks (moved into the current frame) is this value or more is rejected,
   * and the cluster of the frame is the largest of the others
   * (selectClusterNearHistory()) instead of the dominant cluster. A frame in
   * which every cluster is rejected is skipped. 0 switches the comparison
   * off: every frame takes its dominant cluster, as the original
   * implementation did.
   *
   * The default is 1.5 cells of a 0.1 m map: on the simulated runs of
   * curb_sim the cluster on the tracked curb stayed below 0.10 m, and the far
   * edge of a curb lies 0.2 m or more beside the near one.
   */
  double history_distance_threshold = 0.15;
  /**
   * @brief Frames in a row with every cluster rejected that are skipped.
   *
   * The next such frame gives the tracked curb up: the tracks are removed and
   * the frame starts again from its dominant cluster.
   */
  int max_history_misses = 3;
};

/**
 * @brief Parameters of the polynomial fits.
 */
struct FitConfig {
  /**
   * @brief Polynomial order n.
   *
   * Used by every "at least order + 1 points" check, by the single-frame
   * robust fit, by the tracker prior (CurbDetector copies it into
   * TrackerConfig::fit_order) and by the tracking path fit.
   */
  int order = 3;
  /// Scale of the Cauchy loss of the single-frame robust fit.
  double cauchy_loss_scale = 0.5;
};

/**
 * @brief Parameters of the tracking path.
 */
struct PathConfig {
  /// Spacing of the /tracking_path samples along x [m].
  float sample_interval = 0.2f;
};

/**
 * @brief Complete configuration of CurbDetector.
 *
 * CurbDetector ignores tracker.fit_order and overwrites it with fit.order, so
 * fit.order is the only polynomial order of the pipeline.
 */
struct DetectorConfig {
  /// Elevation preprocessing (crop window, reference cells, filter).
  PreprocessConfig preprocess;
  /// Curb feature extraction.
  FeatureConfig feature;
  /// DBSCAN clustering of the feature points.
  ClusterConfig cluster;
  /// Polynomial order and robust fit.
  FitConfig fit;
  /// Temporal fusion; tracker.fit_order is replaced by fit.order.
  TrackerConfig tracker;
  /// Tracking path sampling.
  PathConfig path;

  /**
   * @brief Checks the parameter values.
   *
   * The checks are written so that NaN values are rejected as well. An empty
   * crop window (all extents 0) is valid. tracker.distance_threshold and
   * tracker.fit_order are not checked.
   *
   * @return One human-readable message per violation, naming the field, the ROS
   *         parameter (if there is one) and the offending value; empty if the
   *         configuration is valid.
   */
  std::vector<std::string> validate() const;
};

}  // namespace curb_detection
