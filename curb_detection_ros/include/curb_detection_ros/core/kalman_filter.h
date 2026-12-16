#pragma once

#include <Eigen/Core>

/**
 * @file
 * @brief Linear Kalman filter with dynamic-size matrices.
 */

namespace curb_detection {

/**
 * @brief Linear Kalman filter without control input.
 *
 * State x (n entries), covariance P (n x n), process noise Q (n x n) and
 * measurement noise R (m x m) are stored; the transition matrix A and the
 * measurement matrix H are passed per call.
 *
 * - predict(A): x = A x, P = A P A^T + Q.
 * - update(H, z): S = H P H^T + R, K = P H^T S^-1 (explicit inverse),
 *   x = x + K (z - H x), P = (I - K H) P.
 *
 * Caller contract: R may be singular (CurbTracker uses R = 0 in the x, z and w
 * directions). After an update the covariance is then singular in those
 * directions, so a second update without a predict in between inverts a
 * singular S and turns the state into NaN. Callers must therefore call
 * predict(), which adds Q, at least once between two update() calls.
 *
 * Dimension preconditions (not checked): A is n x n; H is m x n; z has m
 * entries; R is m x m; P0 and Q are n x n; x0 has n entries.
 */
class KalmanFilter {
 public:
  /// Creates an empty filter (0-dimensional state); only assignment is meaningful afterwards.
  KalmanFilter() = default;

  /**
   * @brief Creates a filter with the given initial state and noise model.
   *
   * @param x0 Initial state (n entries).
   * @param P0 Initial state covariance (n x n).
   * @param Q  Process noise covariance (n x n), added by every predict().
   * @param R  Measurement noise covariance (m x m), used by every update().
   */
  KalmanFilter(Eigen::VectorXd x0, Eigen::MatrixXd P0, Eigen::MatrixXd Q, Eigen::MatrixXd R);

  /**
   * @brief Prediction step: x = A x, P = A P A^T + Q.
   *
   * @param A State transition matrix (n x n).
   * @return The predicted state.
   */
  const Eigen::VectorXd& predict(const Eigen::MatrixXd& A);

  /**
   * @brief Measurement update with an explicit inverse of the innovation covariance.
   *
   * S = H P H^T + R, K = P H^T S^-1, x = x + K (z - H x), P = (I - K H) P.
   *
   * @pre predict() was called since the previous update() (see the class contract).
   * @param H Measurement matrix (m x n).
   * @param z Measurement (m entries).
   * @return The updated state.
   */
  const Eigen::VectorXd& update(const Eigen::MatrixXd& H, const Eigen::VectorXd& z);

  /// Current state estimate x.
  const Eigen::VectorXd& state() const;

  /// Current state covariance P.
  const Eigen::MatrixXd& covariance() const;

 private:
  Eigen::VectorXd x_;
  Eigen::MatrixXd P_;
  Eigen::MatrixXd Q_;
  Eigen::MatrixXd R_;
};

}  // namespace curb_detection
