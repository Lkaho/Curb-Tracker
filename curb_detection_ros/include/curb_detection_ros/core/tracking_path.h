#pragma once

#include <optional>

#include <Eigen/Core>

/**
 * @file
 * @brief Tracking path generation from the fused curb tracks.
 */

namespace curb_detection {

/**
 * @brief Fits a polynomial to the track positions and samples it.
 *
 * The path is the least-squares fit (fitPolynomial()) of the fused curb itself,
 * not a laterally shifted path (Q10). It is sampled with samplePolynomial() from
 * the smallest to the largest track x, so it inherits the float accumulation of
 * the sample positions and the no-progress guard of samplePolynomial(). The path
 * is in the frame of @p track_positions (the current base frame).
 *
 * There is no zero-coefficient fallback (B10): if the fit is unavailable, no
 * path is returned.
 *
 * @param track_positions 2xN track positions (row 0 = x, row 1 = y) in the base frame [m].
 * @param order           Polynomial order.
 * @param sample_interval Sample spacing along x [m].
 * @return 2xM path samples in the base frame; std::nullopt if there are no
 *         tracks, if there are fewer than order + 1 tracks or order < 0, or if
 *         the sample set is empty (e.g. sample_interval <= 0 or NaN).
 */
std::optional<Eigen::Matrix2Xf> generateTrackingPath(const Eigen::Matrix2Xf& track_positions,
                                                     int order, float sample_interval);

}  // namespace curb_detection
