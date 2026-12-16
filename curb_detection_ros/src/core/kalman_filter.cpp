#include "curb_detection_ros/core/kalman_filter.h"

#include <utility>

#include <Eigen/LU>

namespace curb_detection {

KalmanFilter::KalmanFilter(Eigen::VectorXd x0, Eigen::MatrixXd P0, Eigen::MatrixXd Q,
                           Eigen::MatrixXd R)
    : x_(std::move(x0)), P_(std::move(P0)), Q_(std::move(Q)), R_(std::move(R)) {}

const Eigen::VectorXd& KalmanFilter::predict(const Eigen::MatrixXd& A) {
  x_ = A * x_;
  P_ = A * P_ * A.transpose() + Q_;
  return x_;
}

const Eigen::VectorXd& KalmanFilter::update(const Eigen::MatrixXd& H, const Eigen::VectorXd& z) {
  const Eigen::MatrixXd Ht = H.transpose();
  const Eigen::MatrixXd S = H * P_ * Ht + R_;
  const Eigen::MatrixXd K = P_ * Ht * S.inverse();
  x_ = x_ + K * (z - H * x_);
  const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(x_.size(), x_.size());
  P_ = (I - K * H) * P_;
  return x_;
}

const Eigen::VectorXd& KalmanFilter::state() const { return x_; }

const Eigen::MatrixXd& KalmanFilter::covariance() const { return P_; }

}  // namespace curb_detection
