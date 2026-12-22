#include "curb_detection_ros/core/curb_detector.h"

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include <Eigen/LU>

#include "curb_detection_ros/core/bezier.h"
#include "curb_detection_ros/core/dbscan.h"
#include "curb_detection_ros/core/feature_extractor.h"
#include "curb_detection_ros/core/history_matching.h"
#include "curb_detection_ros/core/tracking_path.h"

namespace curb_detection {

namespace {

/// Smallest number of points that a curve is fitted to.
constexpr std::size_t kMinCurvePoints = CubicBezier::kControlPoints;

/// The clusters of a frame reduced to the points that the curve goes through.
struct RowClusters {
  std::vector<Eigen::Vector2f> points;
  DbscanResult clusters;  ///< the same clusters in the same order, as indices into points
};

/// nearestPointPerRow() of every cluster. What lies behind the curb (its far edge,
/// the body of a parked car) is not compared with the tracked curb.
RowClusters firstPointsPerRow(const std::vector<CurbPoint>& points, const DbscanResult& db) {
  RowClusters rows;
  for (const std::vector<std::size_t>& cluster : db.clusters) {
    std::vector<CurbPoint> members;
    members.reserve(cluster.size());
    for (const std::size_t index : cluster) {
      members.push_back(points[index]);
    }
    std::vector<std::size_t> indices;
    for (const CurbPoint& point : nearestPointPerRow(members)) {
      indices.push_back(rows.points.size());
      rows.points.push_back(point.position);
    }
    rows.clusters.clusters.push_back(std::move(indices));
  }
  return rows;
}

}  // namespace

CurbDetector::CurbDetector(DetectorConfig config)
    : config_(std::move(config)),
      preprocessor_(config_.preprocess),
      tracker_(config_.tracker),
      T_base_map_last_(Eigen::Matrix4f::Identity()) {}

DetectionResult CurbDetector::process(const grid_map::GridMap& map,
                                      const Eigen::Matrix4f& T_base_map) {
  DetectionResult r;

  // 1. Elevation preprocessing.
  ElevationPreprocessor::Output pre;
  const ElevationPreprocessor::Status preprocess_status =
      preprocessor_.process(map, T_base_map, pre);
  r.elevation_local = std::move(pre.elevation_local);
  r.ground = pre.ground;
  switch (preprocess_status) {
    case ElevationPreprocessor::Status::kCropFailed:
      r.status = DetectionStatus::kCropFailed;
      return r;
    case ElevationPreprocessor::Status::kGroundUnavailable:
      r.status = DetectionStatus::kGroundUnavailable;
      return r;
    case ElevationPreprocessor::Status::kOk:
      break;
  }

  // 2. Curb feature points; the count is checked before the far-edge removal (Q9).
  classifyCurbCells(pre.crop_grid);
  r.crop_grid = std::move(pre.crop_grid);
  std::vector<CurbPoint> curb_cells = collectCurbPoints(*r.crop_grid);
  if (curb_cells.size() < kMinCurvePoints) {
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
  std::vector<CurbPoint> clustered;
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
      const RowClusters rows = firstPointsPerRow(curb_cells, db);
      const HistorySelection selection = selectClusterNearHistory(
          rows.points, rows.clusters, history, max_distance, kMinCurvePoints);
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
      for (const std::size_t index : db.clusters[static_cast<std::size_t>(id)]) {
        clustered.push_back(curb_cells[index]);
      }
    }
  } else {
    clustered = curb_cells;
  }
  r.clustered_points = toMatrix(positions(clustered));

  // 4. Curb of this frame: a curve through the first point of the cluster in
  // each row, sampled at the map resolution.
  const std::optional<CubicBezier> curve =
      fitCubicBezier(toMatrix(positions(nearestPointPerRow(clustered))));
  if (!curve) {
    r.status = DetectionStatus::kNotEnoughClusterPoints;
    return r;
  }
  r.frame_curb_points = sampleBezier(*curve, static_cast<float>(map.getResolution()));

  // 5. This frame has a fit: its pose is the one the next motion starts from.
  T_base_map_last_ = T_base_map;

  // 6. Temporal fusion.
  tracker_.update(toPointVector(*r.frame_curb_points), T_curr_prev);
  r.predicted_track_points = tracker_.lastPredictedPositions();

  // 7. Tracking path (B10: none if the fit of the tracks is unavailable).
  r.tracking_path = generateTrackingPath(tracker_.trackPositions(), config_.path.sample_interval);
  if (!r.tracking_path) {
    r.status = DetectionStatus::kTrackingPathUnavailable;
  }
  return r;
}

const CurbTracker& CurbDetector::tracker() const { return tracker_; }

const DetectorConfig& CurbDetector::config() const { return config_; }

}  // namespace curb_detection
