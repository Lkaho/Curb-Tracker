#pragma once

#include <string>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "curb_detection_ros/core/types.h"

/**
 * @file
 * @brief Marker visualization of the intermediate detection products.
 */

namespace curb_detection {

/**
 * @brief Publishes the intermediate detection products as
 *        visualization_msgs::msg::Marker messages.
 *
 * Every marker is a SPHERE_LIST with id 0, action ADD, identity orientation
 * and the stamp of the given header. Map-frame markers use the map frame,
 * base-frame markers the base frame given to the constructor (B12). Point sets
 * are 2xN matrices (row 0 = x, row 1 = y) [m].
 */
class Visualizer {
 public:
  /**
   * @brief Creates the publishers of the 8 marker topics on @p node (relative
   *        names, markerQoS(): KeepLast(100), reliable, volatile).
   *
   * @param node          Node the publishers are created on.
   * @param map_frame_id  Frame of the map-frame markers, used unmodified.
   * @param base_frame_id Frame of the base-frame markers, used unmodified.
   */
  Visualizer(rclcpp::Node& node, std::string map_frame_id, std::string base_frame_id);

  /**
   * @brief Publishes the elevation of every map cell on elevation_map_marker (map frame).
   *
   * @param elevation Heights [m], same size as @p map.
   * @param map       Map providing the cell positions (default start index).
   * @param header    Header of the map; only the stamp is used.
   */
  void publishElevationMap(const Eigen::MatrixXf& elevation, const grid_map::GridMap& map,
                           const std_msgs::msg::Header& header) const;

  /**
   * @brief Publishes the base-frame heights on the map grid on filtered_elevation_map
   *        (map frame).
   *
   * @param elevation Heights [m], same size as @p map.
   * @param map       Map providing the cell positions (default start index).
   * @param header    Header of the map; only the stamp is used.
   */
  void publishFilteredElevationMap(const Eigen::MatrixXf& elevation, const grid_map::GridMap& map,
                                   const std_msgs::msg::Header& header) const;

  /// Publishes the known crop grid cells (x, y, height) on crop_elevation_map (base frame).
  void publishCropGrid(const CropGrid& grid, const std_msgs::msg::Header& header) const;

  /// Publishes the curb feature points on curb_before_filter (base frame).
  void publishFeaturePoints(const Eigen::Matrix2Xf& points,
                            const std_msgs::msg::Header& header) const;

  /// Publishes the clustered curb points on curb_after_DBSCAN (base frame).
  void publishClusteredPoints(const Eigen::Matrix2Xf& points,
                              const std_msgs::msg::Header& header) const;

  /// Publishes the sampled single-frame curb on curb (base frame).
  void publishFrameCurbPoints(const Eigen::Matrix2Xf& points,
                              const std_msgs::msg::Header& header) const;

  /**
   * @brief Publishes the predicted track positions on associate_curb_candidate_points
   *        (base frame); columns with a NaN coordinate are skipped.
   */
  void publishPredictedTrackPoints(const Eigen::Matrix2Xf& points,
                                   const std_msgs::msg::Header& header) const;

  /// Publishes the tracking path samples on fitted_fusion_curb (base frame).
  void publishFittedFusionCurb(const Eigen::Matrix2Xf& points,
                               const std_msgs::msg::Header& header) const;

 private:
  std::string map_frame_id_;
  std::string base_frame_id_;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr elevation_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr filtered_elevation_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr crop_elevation_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr feature_points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr clustered_points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr frame_curb_points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr predicted_track_points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr fitted_fusion_curb_pub_;
};

}  // namespace curb_detection
