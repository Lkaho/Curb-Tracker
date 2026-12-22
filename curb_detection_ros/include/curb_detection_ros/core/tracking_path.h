#pragma once

#include <optional>

#include <Eigen/Core>

/**
 * @file
 * @brief Tracking path generation from the fused curb tracks.
 */

namespace curb_detection {

/**
 * @brief Fits a cubic Bezier curve to the track positions and samples it.
 *
 * The path is the fit (fitCubicBezier()) of the fused curb itself, not a
 * laterally shifted path (Q10), sampled at equal distances along the curve
 * (sampleBezier()) in the direction of growing x. The path is in the frame of
 * @p track_positions (the current base frame).
 *
 * If the fit is unavailable, no path is returned (B10).
 *
 * @param track_positions 2xN track positions (row 0 = x, row 1 = y) in the base frame [m].
 * @param sample_interval Distance between neighbouring samples along the path [m].
 * @return 2xM path samples in the base frame; std::nullopt if there are fewer
 *         than CubicBezier::kControlPoints tracks at different positions or
 *         sample_interval is not > 0 (including NaN).
 */
std::optional<Eigen::Matrix2Xf> generateTrackingPath(const Eigen::Matrix2Xf& track_positions,
                                                     float sample_interval);

}  // namespace curb_detection
