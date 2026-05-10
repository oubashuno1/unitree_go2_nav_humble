#ifndef UNITREE_GO2_NAV_HUMBLE__NAVIGATION_MODE_MANAGER_HPP_
#define UNITREE_GO2_NAV_HUMBLE__NAVIGATION_MODE_MANAGER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>

#include <atomic>
#include <chrono>
#include <memory>

namespace unitree_go2_nav_humble
{

/**
 * @brief Navigation mode enumeration
 */
enum class NavigationMode
{
  NAV2,      ///< Nav2 mode - flat navigation using high_level_ctrl + Sport API
  RL_STAIR   ///< RL Stair mode - stair climbing using RL policy
};

/**
 * @brief Transition state enumeration
 */
enum class TransitionState
{
  IDLE,              ///< No transition in progress
  NAV2_TO_STAIR,     ///< Transitioning from NAV2 to RL Stair mode
  STAIR_TO_NAV2      ///< Transitioning from RL Stair to NAV2 mode
};

/**
 * @brief NavigationModeManager class manages transitions between Nav2 and RL Stair modes
 * 
 * This node handles:
 * - Detection of stair entrances via /stair_detected topic
 * - Safe transitions between Nav2 (flat navigation) and RL Stair (stair climbing) modes
 * - Publishing mode status to relevant nodes
 * - Service calls for explicit mode switching
 * 
 * Safety features:
 * - Never switch while robot is moving fast (> 0.3 m/s)
 * - Require explicit confirmation before switching
 * - Timeout protection (10s default)
 * - Battery level check (> 30% for stair climbing)
 */
class NavigationModeManager : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   */
  NavigationModeManager();

  /**
   * @brief Destructor
   */
  ~NavigationModeManager();

  /**
   * @brief Get current navigation mode
   * @return Current NavigationMode
   */
  NavigationMode getCurrentMode() const;

  /**
   * @brief Check if transition is in progress
   * @return true if transitioning
   */
  bool isTransitioning() const;

private:
  // ============================================
  // Mode Transition Logic
  // ============================================

  /**
   * @brief Attempt transition from NAV2 to RL Stair mode
   */
  void transitionToStairMode();

  /**
   * @brief Attempt transition from RL Stair to NAV2 mode
   */
  void transitionToNav2Mode();

  /**
   * @brief Complete NAV2 to RL Stair transition
   */
  void completeNav2ToStairTransition();

  /**
   * @brief Complete RL Stair to NAV2 transition
   */
  void completeStairToNav2Transition();

  /**
   * @brief Revert to previous mode (on timeout or failure)
   */
  void revertTransition();

  /**
   * @brief Reset transition state to idle
   */
  void resetTransitionState();

  // ============================================
  // Safety Checks
  // ============================================

  /**
   * @brief Check if robot velocity is safe for mode switch
   * @param max_velocity Maximum allowed velocity (m/s)
   * @return true if safe to switch
   */
  bool isVelocitySafe(double max_velocity = 0.3) const;

  /**
   * @brief Check if battery level is sufficient for stair climbing
   * @return true if battery is sufficient
   */
  bool isBatterySufficient() const;

  /**
   * @brief Wait for robot to stop moving
   * @param timeout Maximum time to wait (seconds)
   * @return true if robot stopped within timeout
   */
  bool waitForRobotStop(double timeout);

  /**
   * @brief Check if transition timeout has been exceeded
   * @return true if timeout exceeded
   */
  bool isTransitionTimeoutExceeded() const;

  // ============================================
  // Callbacks
  // ============================================

  /**
   * @brief Stair detected callback
   * @param msg Bool message indicating stair detection
   */
  void stairDetectedCallback(const std_msgs::msg::Bool::SharedPtr msg);

  /**
   * @brief Navigation goal callback
   * @param msg PoseStamped navigation goal from Nav2
   */
  void navigationGoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  /**
   * @brief Robot odometry callback for velocity monitoring
   * @param msg Odometry message
   */
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Battery state callback
   * @param msg Battery state message
   */
  void batteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg);

  /**
   * @brief Service handler for switching to stair mode
   * @param request Service request
   * @param response Service response
   */
  void switchToStairModeCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  /**
   * @brief Service handler for switching to Nav2 mode
   * @param request Service request
   * @param response Service response
   */
  void switchToNav2ModeCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  // ============================================
  // Publishers
  // ============================================

  /**
   * @brief Publish stair mode active status
   * @param active true if RL stair mode is active
   */
  void publishStairModeActive(bool active);

  /**
   * @brief Publish Nav2 mode active status
   * @param active true if Nav2 mode is active
   */
  void publishNav2ModeActive(bool active);

  /**
   * @brief Publish mode transition status
   * @param status Status string
   */
  void publishTransitionStatus(const std::string& status);

  /**
   * @brief Publish zero velocity command (for stopping robot)
   */
  void publishZeroVelocity();

  // ============================================
  // Subscribers
  // ============================================
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stair_detected_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr navigation_goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;

  // ============================================
  // Publishers
  // ============================================
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stair_mode_active_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr nav2_mode_active_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_transition_status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  // ============================================
  // Services
  // ============================================
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_to_stair_mode_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_to_nav2_mode_srv_;

  // ============================================
  // State Variables
  // ============================================
  std::atomic<NavigationMode> current_mode_;
  std::atomic<TransitionState> transition_state_;
  
  // Robot state
  double current_velocity_;
  geometry_msgs::msg::PoseStamped current_goal_;
  geometry_msgs::msg::PoseStamped stair_entrance_pose_;
  
  // Battery
  double battery_percentage_;
  
  // Stair detection
  bool stair_detected_;
  bool stair_confirmed_;
  
  // Transition timing
  rclcpp::Time transition_start_time_;
  
  // Previous mode (for revert)
  NavigationMode previous_mode_;

  // ============================================
  // Parameters
  // ============================================
  double stair_approach_distance_;    ///< Distance to stop before stairs (m)
  double transition_timeout_;         ///< Transition timeout (s)
  double min_battery_for_stairs_;     ///< Minimum battery for stair climbing (%)
  double max_velocity_for_switch_;    ///< Max velocity for safe switching (m/s)
  double stop_velocity_threshold_;     ///< Velocity considered as stopped (m/s)
  double stop_timeout_;                ///< Timeout for waiting robot to stop (s)

  // ============================================
  // Timer for transition monitoring
  // ============================================
  rclcpp::TimerBase::SharedPtr transition_timer_;
  void transitionTimerCallback();
};

}  // namespace unitree_go2_nav_humble

#endif  // UNITREE_GO2_NAV_HUMBLE__NAVIGATION_MODE_MANAGER_HPP_
