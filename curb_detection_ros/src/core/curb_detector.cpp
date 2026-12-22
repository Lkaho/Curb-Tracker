#include "curb_detection_ros/core/curb_detector.h"

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include <Eigen/LU>

#include "curb_detection_ros/core/dbscan.h"
#include "curb_detection_ros/core/feature_extractor.h"
#include "curb_detection_ros/core/history_matching.h"
#include "curb_detection_ros/core/polynomial.h"
#include "curb_detection_ros/core/tracking_path.h"

namespace curb_detection {

namespace {

/// Returns @p config with tracker.fit_order = fit.order (fit.order is the only order).
DetectorConfig normalizeConfig(DetectorConfig config) {
  config.tracker.fit_order = config.fit.order;
  return config;
}

}  // namespace

CurbDetector::CurbDetector(DetectorConfig config)
    : config_(normalizeConfig(std::move(config))),
      preprocessor_(config_.preprocess),
      tracker_(config_.tracker),
      T_base_map_last_(Eigen::Matrix4f::Identity()) {}

DetectionResult CurbDetector::process(const grid_map::GridMap& map,
                                      const Eigen::Matrix4f& T_base_map,
                                      const Eigen::Vector2d& robot_position) {
  DetectionResult r;
  const int order = config_.fit.order;
  const std::size_t min_points = static_cast<std::size_t>(order + 1);

  // 1. Elevation preprocessing.
  ElevationPreprocessor::Output pre;
  const ElevationPreprocessor::Status preprocess_status =
      preprocessor_.process(map, T_base_map, robot_position, pre);
  r.elevation_local = std::move(pre.elevation_local);
  switch (preprocess_status) {
    case ElevationPreprocessor::Status::kReferenceUnavailable:
      r.status = DetectionStatus::kReferenceUnavailable;
      return r;
    case ElevationPreprocessor::Status::kCropFailed:
      r.status = DetectionStatus::kCropFailed;
      return r;
    case ElevationPreprocessor::Status::kOk:
      break;
  }

  // 2. Curb feature points; the count is checked before the far-edge removal (Q9).
  classifyCurbCells(pre.crop_grid);
  r.crop_grid = std::move(pre.crop_grid);
  std::vector<CurbPoint> curb_cells = collectCurbPoints(*r.crop_grid);
  if (curb_cells.size() < min_points) {
    r.status = DetectionStatus::kNotEnoughFeaturePoints;
    return r;
  }
  removeFarEdgePoints(curb_cells, config_.feature.far_edge_margin);
  // The cells of the crop grid for the steps that count cells, the centres of
  // the map cells under them for the geometry (see CurbPoint).
  const std::vector<Eigen::Vector2f> cells = cellCentres(curb_cells);
  const std::vector<Eigen::Vector2f> features = positions(curb_cells);
  r.feature_points = toMatrix(features);

  // Motion since the last frame with a successful fit (Q11). PartialPivLU is
  // the algorithm Eigen uses for the inverse of a dynamic-size matrix, so the
  // rounding matches the former Eigen::MatrixX4f inverse of the node (N1).
  const Eigen::Matrix4f T_curr_prev = T_base_map * T_base_map_last_.partialPivLu().inverse();

  // 3. Clustering (B11: skipped if disabled). Without tracks the dominant
  // cluster is taken; with tracks the largest one that they do not contradict.
  std::vector<Eigen::Vector2f> clustered;
  std::vector<Eigen::Vector2f> clustered_cells;
  if (config_.cluster.enable) {
    const auto min_neighbors = static_cast<std::size_t>(std::max(config_.cluster.min_points, 0));
    const DbscanResult db = runDbscan(cells, config_.cluster.radius, min_neighbors);
    const float max_distance = static_cast<float>(config_.cluster.history_distance_threshold);
    const std::vector<Eigen::Vector2f> history =
        max_distance > 0.f ? toPointVector(tracker_.predictPositions(T_curr_prev))
                           : std::vector<Eigen::Vector2f>();
    int id = -1;
    if (history.empty()) {
      id = selectDominantCluster(db);
    } else {
      const HistorySelection selection =
          selectClusterNearHistory(features, db, history, max_distance, min_points);
      if (selection.cluster) {
        id = static_cast<int>(*selection.cluster);
        r.history_distance = selection.distance;
        history_misses_ = 0;
      } else if (selection.rejected == 0) {
        // No cluster that a curve could be fitted to: step 4 reports it.
      } else if (history_misses_ < config_.cluster.max_history_misses) {
        // Every cluster lies beside the tracked curb: keep the tracks and wait.
        ++history_misses_;
        r.clustered_points = Eigen::Matrix2Xf(2, 0);
        r.status = DetectionStatus::kNoClusterNearHistory;
        return r;
      } else {
        // The tracked curb has not been seen for too long: start again.
        tracker_.reset();
        history_misses_ = 0;
        r.history_dropped = true;
        id = selectDominantCluster(db);
      }
    }
    if (id >= 0) {
      clustered = gatherPoints(features, db.clusters[static_cast<std::size_t>(id)]);
      clustered_cells = gatherPoints(cells, db.clusters[static_cast<std::size_t>(id)]);
    }
  } else {
    clustered = features;
    clustered_cells = cells;
  }
  r.clustered_points = toMatrix(clustered);

  // 4. Single-frame robust fit, sampled at the rows of the crop grid.
  if (clustered.size() < min_points) {
    r.status = DetectionStatus::kNotEnoughClusterPoints;
    return r;
  }
  const std::optional<Eigen::VectorXf> coeffs = fitPolynomialRobust(
      *r.clustered_points, order, robot_position, config_.fit.cauchy_loss_scale);
  if (!coeffs) {
    r.status = DetectionStatus::kNotEnoughClusterPoints;
    return r;
  }
  const Eigen::Matrix2Xf cluster_cells = toMatrix(clustered_cells);
  r.frame_curb_points = samplePolynomial(*coeffs, cluster_cells.row(0).minCoeff(),
                                         cluster_cells.row(0).maxCoeff(),
                                         static_cast<float>(map.getResolution()));

  // 5. This frame has a fit: its pose is the one the next motion starts from.
  T_base_map_last_ = T_base_map;

  // 6. Temporal fusion.
  tracker_.update(toPointVector(*r.frame_curb_points), T_curr_prev);
  r.predicted_track_points = tracker_.lastPredictedPositions();

  // 7. Tracking path (B10: none if the fit of the tracks is unavailable).
  r.tracking_path =
      generateTrackingPath(tracker_.trackPositions(), order, config_.path.sample_interval);
  if (!r.tracking_path) {
    r.status = DetectionStatus::kTrackingPathUnavailable;
  }
  return r;
}

const std::optional<HeightReference>& CurbDetector::heightReference() const {
  return preprocessor_.heightReference();
}

const CurbTracker& CurbDetector::tracker() const { return tracker_; }

const DetectorConfig& CurbDetector::config() const { return config_; }

}  // namespace curb_detection
