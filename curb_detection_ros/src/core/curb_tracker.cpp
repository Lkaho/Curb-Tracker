#include "curb_detection_ros/core/curb_tracker.h"

#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

#include "curb_detection_ros/core/polynomial.h"

namespace curb_detection {

namespace {

/// Homogeneous measurement (x, y, 0, 1) of a curb point.
Eigen::VectorXd toMeasurement(const Eigen::Vector2f& point) {
  Eigen::VectorXd z(4);
  z << point.x(), point.y(), 0.0, 1.0;
  return z;
}

}  // namespace

CurbTracker::CurbTracker(TrackerConfig config) : config_(std::move(config)) {}

void CurbTracker::update(const std::vector<Eigen::Vector2f>& measurements,
                         const Eigen::Matrix4f& T_curr_prev) {
  // 1. Initialization: one track per measurement, nothing else.
  if (tracks_.empty()) {
    for (const Eigen::Vector2f& m : measurements) {
      tracks_.push_back(makeTrack(m.x(), m.y()));
    }
    last_predicted_.reset();
    return;
  }

  // 2. Ageing (Q6): the age counts the updates since creation.
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    if (it->age > config_.max_track_age) {
      it = tracks_.erase(it);
    } else {
      ++it->age;
      ++it;
    }
  }

  // 3. Motion compensation, exactly once per track (B7).
  const Eigen::MatrixXd I4 = Eigen::MatrixXd::Identity(4, 4);
  const Eigen::MatrixXd A = T_curr_prev.cast<double>();
  for (CurbTrack& track : tracks_) {
    track.filter.predict(A);
    track.position = track.filter.state().head<2>().cast<float>();
  }
  last_predicted_ = trackPositions();

  // 4. Nearest-neighbour association, many-to-one allowed (Q7).
  std::vector<std::pair<std::size_t, std::size_t>> assignments;
  std::vector<bool> matched(measurements.size(), false);
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    float min_dist = std::numeric_limits<float>::max();
    std::size_t min_index = 0;
    for (std::size_t j = 0; j < tracks_.size(); ++j) {
      const float dist = (measurements[i] - tracks_[j].position).norm();
      if (dist < min_dist) {
        min_dist = dist;
        min_index = j;
      }
    }
    if (min_dist < config_.distance_threshold) {
      assignments.emplace_back(i, min_index);
      matched[i] = true;
    }
  }

  // 5. Kalman updates in measurement order. A track updated before in this call
  // is predicted with I4 first (P += Q): R is zero in x, z and w, so P is zero
  // there after an update and a second update would invert a singular S (B7).
  std::vector<bool> updated(tracks_.size(), false);
  for (const auto& [i, j] : assignments) {
    CurbTrack& track = tracks_[j];
    if (updated[j]) {
      track.filter.predict(I4);
    }
    track.filter.update(I4, toMeasurement(measurements[i]));
    track.position = track.filter.state().head<2>().cast<float>();
    updated[j] = true;
  }

  // 6. New tracks from the unmatched measurements.
  bool has_unmatched = false;
  for (const bool is_matched : matched) {
    if (!is_matched) {
      has_unmatched = true;
      break;
    }
  }
  if (!has_unmatched) {
    return;
  }
  // The prior fit uses the tracks after steps 3 and 5 only, not the new tracks.
  const auto coeffs = fitPolynomial(trackPositions(), config_.fit_order);
  for (std::size_t i = 0; i < measurements.size(); ++i) {
    if (matched[i]) {
      continue;
    }
    const Eigen::Vector2f& m = measurements[i];
    // Prior y: the fit at the measurement x (B8), or the measured y without a fit (B9).
    double prior_y = m.y();
    if (coeffs) {
      prior_y = 0.0;
      const int n = static_cast<int>(coeffs->size()) - 1;
      for (int j = 0; j <= n; ++j) {
        prior_y += (*coeffs)(j) * std::pow(static_cast<double>(m.x()), n - j);
      }
    }
    CurbTrack track = makeTrack(m.x(), static_cast<float>(prior_y));
    track.filter.predict(I4);
    track.filter.update(I4, toMeasurement(m));
    track.position = track.filter.state().head<2>().cast<float>();
    track.age = 0;
    tracks_.push_back(std::move(track));
  }
}

const std::vector<CurbTrack>& CurbTracker::tracks() const { return tracks_; }

Eigen::Matrix2Xf CurbTracker::trackPositions() const {
  Eigen::Matrix2Xf positions(2, static_cast<Eigen::Index>(tracks_.size()));
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    positions.col(static_cast<Eigen::Index>(i)) = tracks_[i].position;
  }
  return positions;
}

const std::optional<Eigen::Matrix2Xf>& CurbTracker::lastPredictedPositions() const {
  return last_predicted_;
}

Eigen::Matrix2Xf CurbTracker::predictPositions(const Eigen::Matrix4f& T_curr_prev) const {
  const Eigen::Matrix4d A = T_curr_prev.cast<double>();
  std::vector<Eigen::Vector2f> moved;
  moved.reserve(tracks_.size());
  for (const CurbTrack& track : tracks_) {
    if (track.age > config_.max_track_age) {
      continue;
    }
    const Eigen::Vector4d state = A * track.filter.state();
    moved.push_back(state.head<2>().cast<float>());
  }
  Eigen::Matrix2Xf positions(2, static_cast<Eigen::Index>(moved.size()));
  for (std::size_t i = 0; i < moved.size(); ++i) {
    positions.col(static_cast<Eigen::Index>(i)) = moved[i];
  }
  return positions;
}

void CurbTracker::reset() {
  tracks_.clear();
  last_predicted_.reset();
}

const TrackerConfig& CurbTracker::config() const { return config_; }

CurbTrack CurbTracker::makeTrack(float x, float y) const {
  Eigen::VectorXd x0(4);
  x0 << x, y, 0.0, 1.0;
  Eigen::MatrixXd R = Eigen::MatrixXd::Zero(4, 4);
  R(1, 1) = std::pow(config_.measurement_noise_y, 2);
  const Eigen::MatrixXd Q = config_.process_noise * Eigen::MatrixXd::Identity(4, 4);
  CurbTrack track;
  track.position = Eigen::Vector2f(x, y);
  track.age = 0;
  track.filter = KalmanFilter(std::move(x0), R, Q, R);
  return track;
}

}  // namespace curb_detection
