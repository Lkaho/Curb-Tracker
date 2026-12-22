#include "curb_detection_ros/core/history_matching.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace curb_detection {

namespace {

/// The points of @p points with x in [x_low, x_high].
std::vector<Eigen::Vector2f> pointsInRange(const std::vector<Eigen::Vector2f>& points, float x_low,
                                           float x_high) {
  std::vector<Eigen::Vector2f> inside;
  for (const Eigen::Vector2f& point : points) {
    if (point.x() >= x_low && point.x() <= x_high) {
      inside.push_back(point);
    }
  }
  return inside;
}

/// Mean distance from the points of @p from to their nearest point of @p to; both non-empty.
float meanNearestDistance(const std::vector<Eigen::Vector2f>& from,
                          const std::vector<Eigen::Vector2f>& to) {
  double sum = 0.0;
  for (const Eigen::Vector2f& point : from) {
    float nearest = std::numeric_limits<float>::max();
    for (const Eigen::Vector2f& other : to) {
      nearest = std::min(nearest, (point - other).squaredNorm());
    }
    sum += std::sqrt(static_cast<double>(nearest));
  }
  return static_cast<float>(sum / static_cast<double>(from.size()));
}

}  // namespace

std::optional<float> chamferDistance(const std::vector<Eigen::Vector2f>& a,
                                     const std::vector<Eigen::Vector2f>& b,
                                     std::size_t min_points) {
  if (a.empty() || b.empty()) {
    return std::nullopt;
  }
  const auto by_x = [](const Eigen::Vector2f& lhs, const Eigen::Vector2f& rhs) {
    return lhs.x() < rhs.x();
  };
  const auto [a_min, a_max] = std::minmax_element(a.begin(), a.end(), by_x);
  const auto [b_min, b_max] = std::minmax_element(b.begin(), b.end(), by_x);
  const float x_low = std::max(a_min->x(), b_min->x());
  const float x_high = std::min(a_max->x(), b_max->x());
  const std::vector<Eigen::Vector2f> a_common = pointsInRange(a, x_low, x_high);
  const std::vector<Eigen::Vector2f> b_common = pointsInRange(b, x_low, x_high);
  const std::size_t needed = std::max<std::size_t>(min_points, 1);
  if (a_common.size() < needed || b_common.size() < needed) {
    return std::nullopt;
  }
  return 0.5f * (meanNearestDistance(a_common, b_common) + meanNearestDistance(b_common, a_common));
}

HistorySelection selectClusterNearHistory(const std::vector<Eigen::Vector2f>& points,
                                          const DbscanResult& result,
                                          const std::vector<Eigen::Vector2f>& history,
                                          float max_distance, std::size_t min_points) {
  struct Candidate {
    std::size_t cluster;
    std::size_t size;
    std::optional<float> distance;
  };
  HistorySelection selection;
  std::vector<Candidate> candidates;
  std::size_t largest_rejected = 0;
  for (std::size_t i = 0; i < result.clusters.size(); ++i) {
    const std::size_t size = result.clusters[i].size();
    if (size < min_points) {
      continue;
    }
    const std::optional<float> distance =
        chamferDistance(gatherPoints(points, result.clusters[i]), history, min_points);
    // Written so that a NaN threshold rejects every cluster with a distance.
    if (distance && !(*distance < max_distance)) {
      ++selection.rejected;
      largest_rejected = std::max(largest_rejected, size);
    } else {
      candidates.push_back({i, size, distance});
    }
  }

  const Candidate* best = nullptr;
  for (const Candidate& candidate : candidates) {
    if (!candidate.distance && candidate.size <= largest_rejected) {
      continue;  // unconfirmed, and something as large contradicts the history
    }
    bool better = best == nullptr || candidate.size > best->size;
    if (!better && candidate.size == best->size && candidate.distance) {
      better = !best->distance || *candidate.distance < *best->distance;
    }
    if (better) {
      best = &candidate;
    }
  }
  if (best != nullptr) {
    selection.cluster = best->cluster;
    selection.distance = best->distance;
  }
  return selection;
}

}  // namespace curb_detection
