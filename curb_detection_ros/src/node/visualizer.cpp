#include "curb_detection_ros/node/visualizer.h"

#include <cmath>
#include <utility>

#include <geometry_msgs/Point.h>
#include <visualization_msgs/Marker.h>

namespace curb_detection {

namespace {

/**
 * @brief Creates a SPHERE_LIST marker without points.
 *
 * @param frame_id Frame of the marker.
 * @param header   Header whose stamp the marker gets.
 * @param ns       Marker namespace.
 * @param scale    Sphere diameter [m] in x, y and z.
 * @param r, g, b, a Colour.
 */
visualization_msgs::Marker makeSphereList(const std::string& frame_id,
                                          const std_msgs::Header& header, const std::string& ns,
                                          double scale, float r, float g, float b, float a) {
  visualization_msgs::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = header.stamp;
  marker.ns = ns;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.id = 0;
  marker.type = visualization_msgs::Marker::SPHERE_LIST;
  marker.scale.x = scale;
  marker.scale.y = scale;
  marker.scale.z = scale;
  marker.color.r = r;
  marker.color.g = g;
  marker.color.b = b;
  marker.color.a = a;
  return marker;
}

/// Appends one point per map cell, row by row: (cell centre x, cell centre y, value).
void appendGridPoints(const Eigen::MatrixXf& values, const grid_map::GridMap& map,
                      visualization_msgs::Marker& marker) {
  for (int i = 0; i < values.rows(); ++i) {
    for (int j = 0; j < values.cols(); ++j) {
      grid_map::Position position;
      map.getPosition(grid_map::Index(i, j), position);
      geometry_msgs::Point p;
      p.x = position.x();
      p.y = position.y();
      p.z = values(i, j);
      marker.points.push_back(p);
    }
  }
}

/**
 * @brief Appends one point (x, y, @p z) per column of @p points.
 *
 * If @p skip_nan is true, columns with a NaN x or y are skipped.
 */
void appendPoints(const Eigen::Matrix2Xf& points, double z, bool skip_nan,
                  visualization_msgs::Marker& marker) {
  for (Eigen::Index i = 0; i < points.cols(); ++i) {
    if (skip_nan && (std::isnan(points(0, i)) || std::isnan(points(1, i)))) {
      continue;
    }
    geometry_msgs::Point p;
    p.x = points(0, i);
    p.y = points(1, i);
    p.z = z;
    marker.points.push_back(p);
  }
}

}  // namespace

Visualizer::Visualizer(ros::NodeHandle nh, std::string map_frame_id, std::string base_frame_id)
    : map_frame_id_(std::move(map_frame_id)), base_frame_id_(std::move(base_frame_id)) {
  frame_curb_points_pub_ = nh.advertise<visualization_msgs::Marker>("curb", 100);
  feature_points_pub_ = nh.advertise<visualization_msgs::Marker>("curb_before_filter", 100);
  clustered_points_pub_ = nh.advertise<visualization_msgs::Marker>("curb_after_DBSCAN", 100);
  elevation_map_pub_ = nh.advertise<visualization_msgs::Marker>("elevation_map_marker", 100);
  filtered_elevation_map_pub_ =
      nh.advertise<visualization_msgs::Marker>("filtered_elevation_map", 100);
  crop_elevation_map_pub_ = nh.advertise<visualization_msgs::Marker>("crop_elevation_map", 100);
  predicted_track_points_pub_ =
      nh.advertise<visualization_msgs::Marker>("associate_curb_candidate_points", 100);
  fitted_fusion_curb_pub_ = nh.advertise<visualization_msgs::Marker>("fitted_fusion_curb", 100);
}

void Visualizer::publishElevationMap(const Eigen::MatrixXf& elevation,
                                     const grid_map::GridMap& map,
                                     const std_msgs::Header& header) const {
  visualization_msgs::Marker marker = makeSphereList(map_frame_id_, header, "original_elevation_map",
                                                     0.07, 1.0f, 0.5f, 0.5f, 1.0f);
  appendGridPoints(elevation, map, marker);
  elevation_map_pub_.publish(marker);
}

void Visualizer::publishFilteredElevationMap(const Eigen::MatrixXf& elevation,
                                             const grid_map::GridMap& map,
                                             const std_msgs::Header& header) const {
  visualization_msgs::Marker marker = makeSphereList(
      map_frame_id_, header, "elevation_map_after_filter", 0.07, 1.0f, 0.5f, 0.0f, 1.0f);
  appendGridPoints(elevation, map, marker);
  filtered_elevation_map_pub_.publish(marker);
}

void Visualizer::publishCropGrid(const CropGrid& grid, const std_msgs::Header& header) const {
  visualization_msgs::Marker marker =
      makeSphereList(base_frame_id_, header, "crop_elevation_map", 0.1, 0.0f, 0.0f, 1.0f, 1.0f);
  for (int i = 0; i < grid.rows(); ++i) {
    for (int j = 0; j < grid.cols(); ++j) {
      const CropCell& cell = grid.at(i, j);
      geometry_msgs::Point p;
      p.x = cell.position(0);
      p.y = cell.position(1);
      p.z = cell.height;
      marker.points.push_back(p);
    }
  }
  crop_elevation_map_pub_.publish(marker);
}

void Visualizer::publishFeaturePoints(const Eigen::Matrix2Xf& points,
                                      const std_msgs::Header& header) const {
  // The namespace keeps the original spelling.
  visualization_msgs::Marker marker = makeSphereList(
      base_frame_id_, header, "curb_points_berfore_filter", 0.07, 0.7f, 0.88f, 0.93f, 1.0f);
  appendPoints(points, 0.05, false, marker);
  feature_points_pub_.publish(marker);
}

void Visualizer::publishClusteredPoints(const Eigen::Matrix2Xf& points,
                                        const std_msgs::Header& header) const {
  visualization_msgs::Marker marker = makeSphereList(
      base_frame_id_, header, "curb_points_after_DBSCAN", 0.07, 1.0f, 0.0f, 0.0f, 1.0f);
  appendPoints(points, 0.05, false, marker);
  clustered_points_pub_.publish(marker);
}

void Visualizer::publishFrameCurbPoints(const Eigen::Matrix2Xf& points,
                                        const std_msgs::Header& header) const {
  visualization_msgs::Marker marker =
      makeSphereList(base_frame_id_, header, "fit_curb_points", 0.08, 0.0f, 1.0f, 0.0f, 1.0f);
  appendPoints(points, -0.05, false, marker);
  frame_curb_points_pub_.publish(marker);
}

void Visualizer::publishPredictedTrackPoints(const Eigen::Matrix2Xf& points,
                                             const std_msgs::Header& header) const {
  visualization_msgs::Marker marker = makeSphereList(base_frame_id_, header, "associate_curb_points",
                                                     0.07, 1.0f, 0.0f, 0.0f, 1.0f);
  appendPoints(points, 0.05, true, marker);
  predicted_track_points_pub_.publish(marker);
}

void Visualizer::publishFittedFusionCurb(const Eigen::Matrix2Xf& points,
                                         const std_msgs::Header& header) const {
  visualization_msgs::Marker marker =
      makeSphereList(base_frame_id_, header, "fitted_fusion_curb", 0.07, 1.0f, 1.0f, 0.0f, 1.0f);
  appendPoints(points, 0.0, false, marker);
  fitted_fusion_curb_pub_.publish(marker);
}

}  // namespace curb_detection
