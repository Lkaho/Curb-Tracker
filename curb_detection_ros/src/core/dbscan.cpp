#include "curb_detection_ros/core/dbscan.h"

#include <memory>
#include <new>
#include <numeric>
#include <queue>
#include <set>

#include "kdtree.h"

namespace curb_detection {
namespace {

using KdTreePtr = std::unique_ptr<kdtree, decltype(&kd_free)>;
using KdResPtr = std::unique_ptr<kdres, decltype(&kd_res_free)>;

/// Indices of the points within `radius` of points[pid], in kd-tree result order, pid excluded.
std::vector<std::size_t> regionQuery(kdtree* tree, const std::vector<Eigen::Vector2f>& points,
                                     std::size_t pid, float radius) {
  const double pos[2] = {static_cast<double>(points[pid].x()),
                         static_cast<double>(points[pid].y())};
  KdResPtr res(kd_nearest_range(tree, pos, static_cast<double>(radius)), &kd_res_free);
  if (!res) {
    throw std::bad_alloc();
  }
  std::vector<std::size_t> neighbors;
  while (!kd_res_end(res.get())) {
    const auto* item = static_cast<const Eigen::Vector2f*>(kd_res_item_data(res.get()));
    const auto idx = static_cast<std::size_t>(item - points.data());
    if (idx != pid) {
      neighbors.push_back(idx);
    }
    kd_res_next(res.get());
  }
  return neighbors;
}

}  // namespace

DbscanResult runDbscan(const std::vector<Eigen::Vector2f>& points, float radius,
                       std::size_t min_neighbors) {
  DbscanResult result;
  const std::size_t n = points.size();
  if (n == 0 || !(radius > 0.0f) || min_neighbors == 0) {
    result.noise.resize(n);
    std::iota(result.noise.begin(), result.noise.end(), std::size_t{0});
    return result;
  }

  // The data pointer of each kd-tree node is the address of its point, so the
  // index is recovered by pointer difference in regionQuery().
  KdTreePtr tree(kd_create(2), &kd_free);
  if (!tree) {
    throw std::bad_alloc();
  }
  for (std::size_t i = 0; i < n; ++i) {
    const double pos[2] = {static_cast<double>(points[i].x()), static_cast<double>(points[i].y())};
    if (kd_insert(tree.get(), pos, const_cast<Eigen::Vector2f*>(&points[i])) != 0) {
      throw std::bad_alloc();
    }
  }

  std::vector<bool> visited(n, false);
  std::vector<bool> assigned(n, false);
  // Points already queued for (or seeding) the cluster being expanded.
  std::set<std::size_t> border_set;

  const auto add_to_cluster = [&](std::size_t pid, std::size_t cid) {
    result.clusters[cid].push_back(pid);
    assigned[pid] = true;
  };

  // Breadth-first expansion. Only core points join the cluster; a non-core
  // point is marked visited and stays noise.
  const auto expand_cluster = [&](std::size_t cid, const std::vector<std::size_t>& neighbors) {
    std::queue<std::size_t> queue;
    for (const std::size_t idx : neighbors) {
      queue.push(idx);
      border_set.insert(idx);
    }
    while (!queue.empty()) {
      const std::size_t pid = queue.front();
      queue.pop();
      if (visited[pid]) {
        continue;
      }
      visited[pid] = true;
      const std::vector<std::size_t> pid_neighbors = regionQuery(tree.get(), points, pid, radius);
      if (pid_neighbors.size() < min_neighbors) {
        continue;
      }
      add_to_cluster(pid, cid);
      for (const std::size_t idx : pid_neighbors) {
        if (border_set.insert(idx).second) {
          queue.push(idx);
        }
      }
    }
  };

  for (std::size_t pid = 0; pid < n; ++pid) {
    border_set.clear();
    if (visited[pid]) {
      continue;
    }
    visited[pid] = true;
    const std::vector<std::size_t> neighbors = regionQuery(tree.get(), points, pid, radius);
    if (neighbors.size() < min_neighbors) {
      continue;
    }
    const std::size_t cid = result.clusters.size();
    result.clusters.emplace_back();
    border_set.insert(pid);
    add_to_cluster(pid, cid);
    expand_cluster(cid, neighbors);
  }

  for (std::size_t i = 0; i < n; ++i) {
    if (!assigned[i]) {
      result.noise.push_back(i);
    }
  }
  return result;
}

int selectDominantCluster(const DbscanResult& result) {
  int best = -1;
  std::size_t best_size = result.noise.size();
  for (std::size_t i = 0; i < result.clusters.size(); ++i) {
    if (result.clusters[i].size() >= best_size) {
      best = static_cast<int>(i);
      best_size = result.clusters[i].size();
    }
  }
  return best;
}

std::vector<Eigen::Vector2f> gatherPoints(const std::vector<Eigen::Vector2f>& points,
                                          const std::vector<std::size_t>& indices) {
  std::vector<Eigen::Vector2f> gathered;
  gathered.reserve(indices.size());
  for (const std::size_t idx : indices) {
    gathered.push_back(points[idx]);
  }
  return gathered;
}

}  // namespace curb_detection
