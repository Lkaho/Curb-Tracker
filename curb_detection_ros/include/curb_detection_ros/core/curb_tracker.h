#pragma once

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "curb_detection_ros/core/config.h"
#include "curb_detection_ros/core/kalman_filter.h"

/**
 * @file
 * @brief Temporal fusion of per-frame curb points with Kalman-filtered tracks.
 */

namespace curb_detection {

/**
 * @brief One fused curb point.
 *
 * The filter state is the homogeneous base-frame point (x, y, z, w) with
 * z = 0 and w = 1. After every CurbTracker::update, position equals the first
 * two state entries (cast to float).
 */
struct CurbTrack {
  /// Track position in the current base frame [m] (x forward, y left).
  Eigen::Vector2f position = Eigen::Vector2f::Zero();
  /// Number of updates since the track was created; not reset by a match (Q6).
  int age = 0;
  /// Kalman filter of the homogeneous position.
  KalmanFilter filter;
};

/**
 * @brief Fuses the curb points of consecutive frames into Kalman-filtered tracks.
 *
 * Each track filters the homogeneous point (x, y, 0, 1) with H = I4,
 * Q = process_noise * I4, R = diag(0, measurement_noise_y^2, 0, 0) and P0 = R,
 * so x is taken from the measurement and only y is smoothed.
 *
 * update(measurements, T_curr_prev) runs these steps:
 * 1. Without tracks: one track per measurement (state = measurement), no
 *    predict and no update; lastPredictedPositions() is reset to std::nullopt.
 *    Nothing else is done.
 * 2. Ageing: tracks with age > max_track_age are erased, the others are aged
 *    by one. The age counts the calls since creation and is not reset by a
 *    match (Q6), so a track survives max_track_age + 1 later calls.
 * 3. Motion compensation: every remaining track is predicted once with
 *    A = T_curr_prev. lastPredictedPositions() stores the positions now.
 * 4. Association: each measurement, in order, is associated with its nearest
 *    track if the distance is strictly less than distance_threshold (ties go
 *    to the lower track index). Several measurements may be associated with
 *    the same track (many-to-one, Q7).
 * 5. Kalman updates in measurement order with H = I4. A track that was
 *    already updated in this call is first predicted with A = I4 (state
 *    unchanged, P += Q), so that the singular R never meets a singular P (see
 *    KalmanFilter). Every update is therefore preceded by a predict.
 * 6. Unmatched measurements, in order, become new tracks. Their y prior is the
 *    polynomial of order fit_order fitted once to the track positions after
 *    steps 3 and 5, evaluated at the measurement x; if the fit is unavailable
 *    (fitPolynomial() returns std::nullopt: fewer than fit_order + 1 tracks,
 *    or fit_order < 0) the prior is the measured y. Each new track is
 *    predicted with I4 and updated with its measurement in the same call, and
 *    starts with age 0.
 *
 * T_curr_prev maps points from the previous base frame to the current one
 * (CurbDetector passes T_base_map * T_base_map_last^-1). It is applied exactly
 * once per track per call, to matched and unmatched tracks alike, so the
 * position always equals the filter state. Unmatched tracks are not updated,
 * so their covariance grows by Q per call (standard Kalman filter).
 */
class CurbTracker {
 public:
  /**
   * @brief Creates a tracker without tracks.
   *
   * @param config Association, ageing, noise and prior parameters.
   */
  explicit CurbTracker(TrackerConfig config);

  /**
   * @brief Fuses the curb points of one frame (see the class description).
   *
   * @param measurements Curb points of the current frame in the current base frame [m].
   * @param T_curr_prev  Homogeneous transform from the previous base frame to the current one.
   */
  void update(const std::vector<Eigen::Vector2f>& measurements, const Eigen::Matrix4f& T_curr_prev);

  /// Current tracks: the surviving tracks in their previous order, then the new ones.
  const std::vector<CurbTrack>& tracks() const;

  /**
   * @brief Positions of the current tracks.
   *
   * @return 2xN matrix; column i is tracks()[i].position (2x0 without tracks).
   */
  Eigen::Matrix2Xf trackPositions() const;

  /**
   * @brief Track positions after ageing and motion compensation of the last update.
   *
   * @return std::nullopt after construction, after reset() and after an
   *         update() that started without tracks; otherwise the 2xN positions
   *         after ageing and motion compensation, before association (2x0 if
   *         ageing erased every track).
   */
  const std::optional<Eigen::Matrix2Xf>& lastPredictedPositions() const;

  /**
   * @brief Positions the tracks would have after the ageing and the motion
   *        compensation of an update() with @p T_curr_prev.
   *
   * These are the tracks a new frame would be associated with: the tracks of
   * age > max_track_age are left out and the others are moved with
   * @p T_curr_prev, as in the steps 2 and 3 of update(). The tracker is not
   * changed.
   *
   * @param T_curr_prev Homogeneous transform from the previous base frame to the current one.
   * @return 2xN positions in the current base frame (2x0 without such tracks).
   */
  Eigen::Matrix2Xf predictPositions(const Eigen::Matrix4f& T_curr_prev) const;

  /// Removes all tracks and clears lastPredictedPositions().
  void reset();

  /// Configuration given at construction.
  const TrackerConfig& config() const;

 private:
  /**
   * Creates a track at (x, y) with state (x, y, 0, 1), P0 = R and age 0; no
   * predict or update is done.
   */
  CurbTrack makeTrack(float x, float y) const;

  TrackerConfig config_;
  std::vector<CurbTrack> tracks_;
  std::optional<Eigen::Matrix2Xf> last_predicted_;
};

}  // namespace curb_detection
