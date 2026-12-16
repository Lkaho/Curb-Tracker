#pragma once

#include <string>

#include <Eigen/Core>
#include <grid_map_core/GridMap.hpp>
#include <ros/node_handle.h>
#include <ros/publisher.h>
#include <std_msgs/Header.h>

#include "curb_detection_ros/core/types.h"

/**
 * @file
 * @brief Marker visualization of the intermediate detection products.
 */

namespace curb_detection {

/**
 * @brief Publishes the intermediate detection products as
 *        visualization_msgs::Marker messages.
 *
 * Every marker is a SPHERE_LIST with id 0, action ADD, identity orientation
 * and the stamp of the given header. Map-frame markers use the map frame,
 * base-frame markers the base frame given to the constructor (B12). Point sets
 * are 2xN matrices (row 0 = x, row 1 = y) [m].
 */
class Visualizer {
 public:
  /**
   * @brief Advertises the 8 marker topics (relative names, queue size 100) on @p nh.
   *
   * @param nh            NodeHandle the topics are advertised on.
   * @param map_frame_id  Frame of the map-frame markers, used unmodified.
   * @param base_frame_id Frame of the base-frame markers, used unmodified.
   */
  Visualizer(ros::NodeHandle nh, std::string map_frame_id, std::string base_frame_id);

  /**
   * @brief Publishes the elevation of every map cell on elevation_map_marker (map frame).
   *
   * @param elevation Heights [m], same size as @p map.
   * @param map       Map providing the cell positions (default start index).
   * @param header    Header of the map; only the stamp is used.
   */
  void publishElevationMap(const Eigen::MatrixXf& elevation, const grid_map::GridMap& map,
                           const std_msgs::Header& header) const;

  /**
   * @brief Publishes the base-frame heights on the map grid on filtered_elevation_map
   *        (map frame).
   *
   * @param elevation Heights [m], same size as @p map.
   * @param map       Map providing the cell positions (default start index).
   * @param header    Header of the map; only the stamp is used.
   */
  void publishFilteredElevationMap(const Eigen::MatrixXf& elevation, const grid_map::GridMap& map,
                                   const std_msgs::Header& header) const;

  /// Publishes the crop grid cells (x, y, height) on crop_elevation_map (base frame).
  void publishCropGrid(const CropGrid& grid, const std_msgs::Header& header) const;

  /// Publishes the curb feature points on curb_before_filter (base frame).
  void publishFeaturePoints(const Eigen::Matrix2Xf& points, const std_msgs::Header& header) const;

  /// Publishes the clustered curb points on curb_after_DBSCAN (base frame).
  void publishClusteredPoints(const Eigen::Matrix2Xf& points,
                              const std_msgs::Header& header) const;

  /// Publishes the sampled single-frame curb on curb (base frame).
  void publishFrameCurbPoints(const Eigen::Matrix2Xf& points,
                              const std_msgs::Header& header) const;

  /**
   * @brief Publishes the predicted track positions on associate_curb_candidate_points
   *        (base frame); columns with a NaN coordinate are skipped.
   */
  void publishPredictedTrackPoints(const Eigen::Matrix2Xf& points,
                                   const std_msgs::Header& header) const;

  /// Publishes the tracking path samples on fitted_fusion_curb (base frame).
  void publishFittedFusionCurb(const Eigen::Matrix2Xf& points,
                               const std_msgs::Header& header) const;

 private:
  std::string map_frame_id_;
  std::string base_frame_id_;

  ros::Publisher elevation_map_pub_;
  ros::Publisher filtered_elevation_map_pub_;
  ros::Publisher crop_elevation_map_pub_;
  ros::Publisher feature_points_pub_;
  ros::Publisher clustered_points_pub_;
  ros::Publisher frame_curb_points_pub_;
  ros::Publisher predicted_track_points_pub_;
  ros::Publisher fitted_fusion_curb_pub_;
};

}  // namespace curb_detection
