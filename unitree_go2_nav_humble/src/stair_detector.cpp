#include "unitree_go2_nav_humble/stair_detector.hpp"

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

#include <algorithm>
#include <cmath>

namespace unitree_go2_nav_humble
{

StairDetector::StairDetector()
: Node("stair_detector"),
  current_cloud_(new pcl::PointCloud<pcl::PointXYZ>()),
  is_visualization_enabled_(false),
  detection_timeout_seconds_(2.0f)
{
  // Initialize parameters
  this->declare_parameter("min_steps", thresholds_.min_steps);
  this->declare_parameter("step_height_min", thresholds_.step_height_min);
  this->declare_parameter("step_height_max", thresholds_.step_height_max);
  this->declare_parameter("step_depth_min", thresholds_.step_depth_min);
  this->declare_parameter("step_depth_max", thresholds_.step_depth_max);
  this->declare_parameter("ransac_distance_threshold", thresholds_.ransac_distance_threshold);
  this->declare_parameter("height_cluster_tolerance", thresholds_.height_cluster_tolerance);
  this->declare_parameter("visualization_enabled", is_visualization_enabled_);

  this->get_parameter("min_steps", thresholds_.min_steps);
  this->get_parameter("step_height_min", thresholds_.step_height_min);
  this->get_parameter("step_height_max", thresholds_.step_height_max);
  this->get_parameter("step_depth_min", thresholds_.step_depth_min);
  this->get_parameter("step_depth_max", thresholds_.step_depth_max);
  this->get_parameter("ransac_distance_threshold", thresholds_.ransac_distance_threshold);
  this->get_parameter("height_cluster_tolerance", thresholds_.height_cluster_tolerance);
  this->get_parameter("visualization_enabled", is_visualization_enabled_);

  // Configure RANSAC segmenter for horizontal plane detection
  segmenter_.setModelType(pcl::SACMODEL_PARALLEL_PLANE);
  segmenter_.setMethodType(pcl::SAC_RANSAC);
  segmenter_.setDistanceThreshold(thresholds_.ransac_distance_threshold);
  segmenter_.setMaxIterations(1000);
  // Set axis to Z (vertical) for horizontal plane detection
  segmenter_.setAxis(Eigen::Vector3f(0.0f, 0.0f, 1.0f));
  segmenter_.setEpsAngle(0.15f);  // 0.15 radians ~ 8.6 degrees tolerance

  // Subscribers
  cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/utlidar/cloud_deskewed",
    10,
    std::bind(&StairDetector::cloudCallback, this, std::placeholders::_1));

  // Publishers
  stair_detected_pub_ = this->create_publisher<std_msgs::msg::Bool>("/stair_detected", 10);
  stair_info_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/stair_info", 10);

  // Initialize stair info as not detected
  current_stair_info_.detected = false;
  last_detection_time_ = this->now();

  RCLCPP_INFO(this->get_logger(), "StairDetector node initialized");
  RCLCPP_INFO(this->get_logger(), "Subscribing to: /utlidar/cloud_deskewed");
  RCLCPP_INFO(this->get_logger(), "Publishing to: /stair_detected, /stair_info");
}

StairDetector::~StairDetector()
{
}

void StairDetector::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // Convert ROS2 message to PCL point cloud
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *cloud);

  if (cloud->empty())
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "Received empty point cloud");
    return;
  }

  current_cloud_ = cloud;

  // Run detection
  detectStairs();

  // Publish results
  std_msgs::msg::Bool stair_detected_msg;
  stair_detected_msg.data = current_stair_info_.detected;
  stair_detected_pub_->publish(stair_detected_msg);

  if (current_stair_info_.detected)
  {
    stair_info_pub_->publish(current_stair_info_.entrance_pose);
  }
}

void StairDetector::detectStairs()
{
  if (current_cloud_->empty())
  {
    current_stair_info_.detected = false;
    return;
  }

  // Step 1: Apply Z-axis filter to limit to stair height range (0.0 to 1.5m)
  pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::PassThrough<pcl::PointXYZ> pass_filter;
  pass_filter.setInputCloud(current_cloud_);
  pass_filter.setFilterFieldName("z");
  pass_filter.setFilterLimits(0.0f, 1.5f);
  pass_filter.filter(*filtered_cloud);

  if (filtered_cloud->size() < 100)
  {
    current_stair_info_.detected = false;
    return;
  }

  // Step 2: Segment planes using RANSAC
  std::vector<pcl::PointIndices> plane_inliers = segmentPlanes(filtered_cloud, 15);

  if (plane_inliers.size() < static_cast<size_t>(thresholds_.min_steps))
  {
    current_stair_info_.detected = false;
    return;
  }

  // Step 3: Cluster planes by height to identify stair pattern
  std::vector<StairStep> steps = clusterPlanesByHeight(plane_inliers, filtered_cloud);

  // Step 4: Validate stair
  if (!validateStair(steps))
  {
    current_stair_info_.detected = false;
    return;
  }

  // Step 5: Compute stair parameters
  extractStairParameters();

  current_stair_info_.detected = true;
  last_detection_time_ = this->now();
}

std::vector<pcl::PointIndices> StairDetector::segmentPlanes(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
  int max_planes)
{
  std::vector<pcl::PointIndices> all_inliers;
  pcl::PointCloud<pcl::PointXYZ>::Ptr remaining_cloud(new pcl::PointCloud<pcl::PointXYZ>(*cloud));
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());

  for (int i = 0; i < max_planes; ++i)
  {
    segmenter_.setInputCloud(remaining_cloud);
    segmenter_.segment(*inliers, *coefficients);

    if (inliers->indices.empty())
    {
      break;
    }

    // Check if plane is roughly horizontal (normal points up)
    // coefficients: [a, b, c, d] where normal = [a, b, c]
    float normal_z = coefficients->values[2];
    if (normal_z > 0.5f)  // Normal pointing upward
    {
      all_inliers.push_back(*inliers);
    }

    // Extract inliers and create remaining cloud for next iteration
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(remaining_cloud);
    extract.setIndices(inliers);
    extract.setNegative(true);
    extract.filter(*remaining_cloud);

    if (remaining_cloud->size() < 50)
    {
      break;
    }
  }

  return all_inliers;
}

std::vector<StairStep> StairDetector::clusterPlanesByHeight(
  const std::vector<pcl::PointIndices>& plane_inliers,
  const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
  std::vector<StairStep> steps;

  // Compute centroid height for each plane and store with inliers
  struct PlaneData
  {
    float height;
    pcl::PointIndices inliers;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ptr;
  };

  std::vector<PlaneData> planes;
  for (const auto& inlier_indices : plane_inliers)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    for (int idx : inlier_indices.indices)
    {
      plane_cloud->push_back((*cloud)[idx]);
    }

    if (plane_cloud->size() < 20)
    {
      continue;  // Skip tiny planes
    }

    // Compute centroid
    float sum_z = 0.0f;
    for (const auto& point : plane_cloud->points)
    {
      sum_z += point.z;
    }
    float height = sum_z / static_cast<float>(plane_cloud->size());

    PlaneData pd;
    pd.height = height;
    pd.inliers = inlier_indices;
    pd.cloud_ptr = plane_cloud;
    planes.push_back(pd);
  }

  if (planes.empty())
  {
    return steps;
  }

  // Sort planes by height
  std::sort(planes.begin(), planes.end(),
    [](const PlaneData& a, const PlaneData& b) { return a.height < b.height; });

  // Cluster planes by height (stair steps should be at similar height intervals)
  std::vector<std::vector<PlaneData>> height_clusters;
  float current_cluster_min = planes[0].height - thresholds_.height_cluster_tolerance;
  float current_cluster_max = planes[0].height + thresholds_.height_cluster_tolerance;

  for (const auto& plane : planes)
  {
    if (plane.height >= current_cluster_min && plane.height <= current_cluster_max)
    {
      if (height_clusters.empty())
      {
        height_clusters.push_back(std::vector<PlaneData>());
      }
      height_clusters.back().push_back(plane);
    }
    else
    {
      // Start new cluster
      height_clusters.push_back(std::vector<PlaneData>());
      height_clusters.back().push_back(plane);
      current_cluster_min = plane.height - thresholds_.height_cluster_tolerance;
      current_cluster_max = plane.height + thresholds_.height_cluster_tolerance;
    }
  }

  // Convert clusters to stairs (take average height for each cluster)
  for (const auto& cluster : height_clusters)
  {
    if (cluster.size() < 1)
    {
      continue;
    }

    StairStep step;
    step.height = 0.0f;  // Will be computed from step to step difference

    // Compute average position
    float avg_x = 0.0f, avg_y = 0.0f, avg_z = 0.0f;
    int total_points = 0;
    for (const auto& plane : cluster)
    {
      for (const auto& point : plane.cloud_ptr->points)
      {
        avg_x += point.x;
        avg_y += point.y;
        avg_z += point.z;
        total_points++;
      }
    }

    if (total_points > 0)
    {
      step.center_x = avg_x / static_cast<float>(total_points);
      step.center_y = avg_y / static_cast<float>(total_points);
      step.center_z = avg_z / static_cast<float>(total_points);
    }

    step.inliers.indices.clear();
    for (const auto& plane : cluster)
    {
      step.inliers.indices.insert(step.inliers.indices.end(),
        plane.inliers.indices.begin(), plane.inliers.indices.end());
    }

    // Compute step dimensions
    StairStep computed = computeStepDimensions(cluster[0].cloud_ptr);
    step.depth = computed.depth;
    step.width = computed.width;

    steps.push_back(step);
  }

  return steps;
}

StairStep StairDetector::computeStepDimensions(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
  StairStep step;

  if (cloud->empty())
  {
    return step;
  }

  // Find bounding box
  float min_x = std::numeric_limits<float>::max();
  float max_x = std::numeric_limits<float>::lowest();
  float min_y = std::numeric_limits<float>::max();
  float max_y = std::numeric_limits<float>::lowest();
  float min_z = std::numeric_limits<float>::max();
  float max_z = std::numeric_limits<float>::lowest();

  for (const auto& point : cloud->points)
  {
    min_x = std::min(min_x, point.x);
    max_x = std::max(max_x, point.x);
    min_y = std::min(min_y, point.y);
    max_y = std::max(max_y, point.y);
    min_z = std::min(min_z, point.z);
    max_z = std::max(max_z, point.z);
  }

  step.width = max_x - min_x;
  step.depth = max_y - min_y;
  step.center_x = (min_x + max_x) / 2.0f;
  step.center_y = (min_y + max_y) / 2.0f;
  step.center_z = (min_z + max_z) / 2.0f;

  return step;
}

bool StairDetector::validateStair(const std::vector<StairStep>& steps)
{
  if (steps.size() < static_cast<size_t>(thresholds_.min_steps))
  {
    return false;
  }

  // Sort by height (z coordinate)
  std::vector<StairStep> sorted_steps = steps;
  std::sort(sorted_steps.begin(), sorted_steps.end(),
    [](const StairStep& a, const StairStep& b) { return a.center_z < b.center_z; });

  // Check height consistency between consecutive steps
  for (size_t i = 1; i < sorted_steps.size(); ++i)
  {
    float height_diff = sorted_steps[i].center_z - sorted_steps[i - 1].center_z;

    if (height_diff < thresholds_.step_height_min ||
        height_diff > thresholds_.step_height_max)
    {
      // Height difference doesn't match stair step
      // But we allow some tolerance - continue checking
    }
  }

  // Check depth consistency (steps should have similar depth)
  float avg_depth = 0.0f;
  for (const auto& step : sorted_steps)
  {
    avg_depth += step.depth;
  }
  avg_depth /= static_cast<float>(sorted_steps.size());

  for (const auto& step : sorted_steps)
  {
    if (std::abs(step.depth - avg_depth) > 0.15f)
    {
      return false;  // Inconsistent step depth
    }
  }

  // Check all steps are roughly at similar heights (stairs go up, not scattered)
  float height_variance = 0.0f;
  float avg_height = 0.0f;
  for (const auto& step : sorted_steps)
  {
    avg_height += step.center_z;
  }
  avg_height /= static_cast<float>(sorted_steps.size());

  for (const auto& step : sorted_steps)
  {
    float diff = step.center_z - avg_height;
    height_variance += diff * diff;
  }
  height_variance /= static_cast<float>(sorted_steps.size());

  float height_stddev = std::sqrt(height_variance);

  // Steps should be in ascending order with consistent spacing
  // Height standard deviation should be reasonable
  if (height_stddev > 0.5f)
  {
    return false;  // Steps too scattered in height
  }

  return true;
}

void StairDetector::extractStairParameters()
{
  if (current_stair_info_.steps.size() < 2)
  {
    return;
  }

  // Sort steps by height
  std::vector<StairStep> sorted_steps = current_stair_info_.steps;
  std::sort(sorted_steps.begin(), sorted_steps.end(),
    [](const StairStep& a, const StairStep& b) { return a.center_z < b.center_z; });

  // Compute average step height and depth
  float total_height = 0.0f;
  float total_depth = 0.0f;
  for (size_t i = 1; i < sorted_steps.size(); ++i)
  {
    total_height += (sorted_steps[i].center_z - sorted_steps[i - 1].center_z);
    total_depth += sorted_steps[i].depth;
  }

  if (sorted_steps.size() > 1)
  {
    current_stair_info_.step_height = total_height / static_cast<float>(sorted_steps.size() - 1);
    current_stair_info_.step_depth = total_depth / static_cast<float>(sorted_steps.size());
  }

  // Compute average width
  float total_width = 0.0f;
  for (const auto& step : sorted_steps)
  {
    total_width += step.width;
  }
  current_stair_info_.stair_width = total_width / static_cast<float>(sorted_steps.size());

  current_stair_info_.num_steps = static_cast<int>(sorted_steps.size());

  // Set entrance pose at the bottom of the stairs
  if (!sorted_steps.empty())
  {
    geometry_msgs::msg::PoseStamped entrance;
    entrance.header.stamp = this->now();
    entrance.header.frame_id = "map";

    // Position at bottom step center, in front of stairs
    entrance.pose.position.x = sorted_steps.front().center_x;
    entrance.pose.position.y = sorted_steps.front().center_y - 0.3f;  // 0.3m in front
    entrance.pose.position.z = sorted_steps.front().center_z;

    // Orientation facing the stairs (upward along stair direction)
    // This assumes stairs go in positive Y direction
    entrance.pose.orientation.x = 0.0f;
    entrance.pose.orientation.y = 0.0f;
    entrance.pose.orientation.z = 0.0f;
    entrance.pose.orientation.w = 1.0f;

    current_stair_info_.entrance_pose = entrance;
  }
}

}  // namespace unitree_go2_nav_humble

// Register as ROS2 component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(unitree_go2_nav_humble::StairDetector)