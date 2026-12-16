#pragma once

#include <optional>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>

#include "curb_detection_ros/core/config.h"
#include "curb_detection_ros/core/curb_tracker.h"
#include "curb_detection_ros/core/elevation_preprocessor.h"
#include "curb_detection_ros/core/types.h"

/**
 * @file
 * @brief Complete curb detection pipeline for one elevation map per call.
 */

namespace curb_detection {

/// Outcome of CurbDetector::process().
enum class DetectionStatus {
  /// All stages succeeded; every DetectionResult field except possibly
  /// predicted_track_points is filled.
  kOk,
  /// No reference heights yet and they cannot be determined
  /// (ElevationPreprocessor::Status::kReferenceUnavailable).
  kReferenceUnavailable,
  /// The crop window does not fit into the map (ElevationPreprocessor::Status::kCropFailed).
  kCropFailed,
  /// Fewer than fit.order + 1 curb feature points (counted before the far-edge removal, Q9).
  kNotEnoughFeaturePoints,
  /// Fewer than fit.order + 1 points after clustering, or the robust fit is unavailable.
  kNotEnoughClusterPoints,
  /// The fit of the fused tracks is unavailable or yields no samples (B10).
  kTrackingPathUnavailable,
};

/**
 * @brief Status and intermediate products of CurbDetector::process().
 *
 * All point sets are 2xN matrices (row 0 = x, row 1 = y) in the current base
 * frame [m]. A field is filled when its stage ran, so the filled fields tell how
 * far the pipeline got.
 */
struct DetectionResult {
  /// Outcome of the call.
  DetectionStatus status = DetectionStatus::kOk;
  /// Base-frame heights before binarization; filled on every call.
  std::optional<Eigen::MatrixXf> elevation_local;
  /// Binarized, filtered crop grid with is_curb set; filled if preprocessing succeeded.
  std::optional<CropGrid> crop_grid;
  /// Curb feature points after the far-edge removal; filled if the feature count check passed.
  std::optional<Eigen::Matrix2Xf> feature_points;
  /// Points of the dominant DBSCAN cluster (all feature points if clustering is
  /// disabled; 2x0 if no cluster qualifies); filled whenever feature_points is filled.
  std::optional<Eigen::Matrix2Xf> clustered_points;
  /// Single-frame curb: robust fit sampled at the map resolution; filled if the
  /// cluster count check and the robust fit succeeded.
  std::optional<Eigen::Matrix2Xf> frame_curb_points;
  /// Track positions after ageing and motion compensation
  /// (CurbTracker::lastPredictedPositions()); filled after the tracker update
  /// unless that update started without tracks (e.g. the first successful frame).
  std::optional<Eigen::Matrix2Xf> predicted_track_points;
  /// Tracking path (generateTrackingPath()); filled only with DetectionStatus::kOk.
  std::optional<Eigen::Matrix2Xf> tracking_path;
};

/**
 * @brief Curb detection pipeline with cross-frame state.
 *
 * process() runs these stages in order and stops at the first failure:
 * 1. ElevationPreprocessor::process(): base-frame heights (elevation_local),
 *    binarization, median filter and crop (crop_grid). Failure:
 *    kReferenceUnavailable or kCropFailed.
 * 2. classifyCurbCells() and collectCurbPoints(); fewer than fit.order + 1
 *    points (counted before the far-edge removal, Q9) gives
 *    kNotEnoughFeaturePoints. removeFarEdgePoints() then gives feature_points.
 * 3. Clustering: if cluster.enable, runDbscan() + selectDominantCluster() +
 *    gatherPoints() (empty if no cluster qualifies); otherwise all feature
 *    points are kept (B11). Result: clustered_points.
 * 4. Fewer than fit.order + 1 clustered points, or an unavailable
 *    fitPolynomialRobust(), gives kNotEnoughClusterPoints. The robust fit uses
 *    weight_origin = robot_position (a map-frame position against base-frame
 *    points, kept as in the original, Q3) and is sampled with
 *    samplePolynomial() at the map resolution from the smallest to the largest
 *    clustered x: frame_curb_points.
 * 5. T_curr_prev = T_base_map * T_base_map_last^-1, then the current pose
 *    becomes the last pose.
 * 6. CurbTracker::update() with frame_curb_points and T_curr_prev;
 *    predicted_track_points = CurbTracker::lastPredictedPositions().
 * 7. generateTrackingPath() of the track positions with fit.order and
 *    path.sample_interval: tracking_path, or kTrackingPathUnavailable without
 *    a path (B10: no zero-coefficient fallback).
 *
 * Filled DetectionResult fields per status:
 * - kReferenceUnavailable, kCropFailed: elevation_local only.
 * - kNotEnoughFeaturePoints: elevation_local and crop_grid.
 * - kNotEnoughClusterPoints: additionally feature_points and clustered_points.
 * - kTrackingPathUnavailable: additionally frame_curb_points and
 *   predicted_track_points (the latter unless the tracker update started
 *   without tracks).
 * - kOk: additionally tracking_path.
 *
 * Cross-frame state:
 * - reference heights of the preprocessor: set at the first call where they
 *   can be determined and never updated afterwards (Q5);
 * - the pose of the last call that reached stage 5 (identity initially), so
 *   T_curr_prev is relative to the last frame with a successful fit (Q11);
 * - the tracks of the CurbTracker.
 *
 * The core never logs; the caller reports the status.
 */
class CurbDetector {
 public:
  /**
   * @brief Creates a detector without reference heights, tracks or previous pose.
   *
   * @param config Parameters; config.tracker.fit_order is replaced by config.fit.order.
   *               The values are not validated (see DetectorConfig::validate()).
   */
  explicit CurbDetector(DetectorConfig config);

  /**
   * @brief Runs the pipeline on one elevation map (see the class description).
   *
   * @pre The map uses the default start index (GridMap::convertToDefaultStartIndex()).
   * @pre The map has the layer config().preprocess.elevation_layer.
   * @pre That layer contains no NaN (see replaceNaN()).
   *
   * @param map            Elevation map.
   * @param T_base_map     Transform from the map frame to the current base frame.
   * @param robot_position Robot position used as a map-frame position [m]; it is
   *                       the ground reference cell and the weight origin of the
   *                       robust fit (Q3).
   * @return Status and the intermediate products of the stages that ran.
   */
  DetectionResult process(const grid_map::GridMap& map, const Eigen::Matrix4f& T_base_map,
                          const Eigen::Vector2d& robot_position);

  /// Reference heights of the preprocessor, or std::nullopt while they are not determined.
  const std::optional<HeightReference>& heightReference() const;

  /// Temporal curb fusion state.
  const CurbTracker& tracker() const;

  /// Parameters, with tracker.fit_order equal to fit.order.
  const DetectorConfig& config() const;

 private:
  DetectorConfig config_;
  ElevationPreprocessor preprocessor_;
  CurbTracker tracker_;
  /// Pose of the last call with a successful single-frame fit (Q11).
  Eigen::Matrix4f T_base_map_last_;
};

}  // namespace curb_detection
