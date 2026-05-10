#ifndef UNITREE_GO2_NAV_HUMBLE__STAIR_DETECTOR_HPP_
#define UNITREE_GO2_NAV_HUMBLE__STAIR_DETECTOR_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl_conversions/pcl_conversions.h>

#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

namespace unitree_go2_nav_humble
{

/**
 * @brief Stair detection thresholds
 */
struct StairThresholds
{
  int min_steps = 3;                    ///< Minimum steps to confirm stair
  float step_height_min = 0.12f;       ///< Minimum step height (m)
  float step_height_max = 0.25f;       ///< Maximum step height (m)
  float step_depth_min = 0.25f;        ///< Minimum step depth (m)
  float step_depth_max = 0.40f;        ///< Maximum step depth (m)
  float ransac_distance_threshold = 0.03f;  ///< RANSAC distance threshold (m)
  float height_cluster_tolerance = 0.05f;   ///< Height clustering tolerance (m)
};

/**
 * @brief Single stair step information
 */
struct StairStep
{
  float height;         ///< Step height (m)
  float depth;         ///< Step depth (m)
  float width;         ///< Step width (m)
  float center_x;      ///< Step center X
  float center_y;      ///< Step center Y
  float center_z;      ///< Step center Z
  pcl::PointIndices inliers;  ///< Point cloud inliers for this step
};

/**
 * @brief Complete stair information
 */
struct StairInfo
{
  bool detected;
  float step_height;
  float step_depth;
  float stair_width;
  int num_steps;
  geometry_msgs::msg::PoseStamped entrance_pose;
  std::vector<StairStep> steps;
};

/**
 * @brief StairDetector class detects stairs using LiDAR point cloud data
 * 
 * Uses RANSAC-based plane segmentation to find horizontal planes and
 * identifies stair patterns by clustering planes by height.
 */
class StairDetector : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   */
  StairDetector();

  /**
   * @brief Destructor
   */
  ~StairDetector();

  /**
   * @brief Main detection algorithm - processes point cloud and detects stairs
   */
  void detectStairs();

  /**
   * @brief Compute stair dimensions from detected steps
   */
  void extractStairParameters();

private:
  /**
   * @brief Point cloud callback
   * @param msg Point cloud message
   */
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Segment planes using RANSAC
   * @param cloud Input point cloud
   * @param max_planes Maximum number of planes to segment
   * @return Vector of plane inliers
   */
  std::vector<pcl::PointIndices> segmentPlanes(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    int max_planes = 10);

  /**
   * @brief Cluster planes by height to identify stair pattern
   * @param plane_inliers Vector of plane inliers
   * @param cloud Input point cloud
   * @return Vector of clustered steps
   */
  std::vector<StairStep> clusterPlanesByHeight(
    const std::vector<pcl::PointIndices>& plane_inliers,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud);

  /**
   * @brief Compute step dimensions from point cloud
   * @param cloud Point cloud for step
   * @return StairStep with computed dimensions
   */
  StairStep computeStepDimensions(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud);

  /**
   * @brief Validate if detected steps form a valid stair
   * @param steps Vector of detected steps
   * @return true if valid stair detected
   */
  bool validateStair(const std::vector<StairStep>& steps);

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

  // Publishers
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stair_detected_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr stair_info_pub_;

  // Point cloud processing
  pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud_;
  StairInfo current_stair_info_;

  // RANSAC segmenter
  pcl::SACSegmentation<pcl::PointXYZ> segmenter_;

  // Thresholds
  StairThresholds thresholds_;

  // Parameters
  bool is_visualization_enabled_;
  rclcpp::Time last_detection_time_;
  float detection_timeout_seconds_;
};

}  // namespace unitree_go2_nav_humble

#endif  // UNITREE_GO2_NAV_HUMBLE__STAIR_DETECTOR_HPP_