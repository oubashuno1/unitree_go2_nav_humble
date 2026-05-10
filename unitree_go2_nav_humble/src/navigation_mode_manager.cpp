#include <unitree_go2_nav_humble/navigation_mode_manager.hpp>

namespace unitree_go2_nav_humble
{

NavigationModeManager::NavigationModeManager()
: Node("navigation_mode_manager"),
  current_mode_(NavigationMode::NAV2),
  transition_state_(TransitionState::IDLE),
  current_velocity_(0.0),
  battery_percentage_(100.0),
  stair_detected_(false),
  stair_confirmed_(false),
  previous_mode_(NavigationMode::NAV2)
{
  // Initialize parameters
  this->declare_parameter("stair_approach_distance", 1.0);
  this->declare_parameter("transition_timeout", 10.0);
  this->declare_parameter("min_battery_for_stairs", 30.0);
  this->declare_parameter("max_velocity_for_switch", 0.3);
  this->declare_parameter("stop_velocity_threshold", 0.01);
  this->declare_parameter("stop_timeout", 5.0);

  this->get_parameter("stair_approach_distance", stair_approach_distance_);
  this->get_parameter("transition_timeout", transition_timeout_);
  this->get_parameter("min_battery_for_stairs", min_battery_for_stairs_);
  this->get_parameter("max_velocity_for_switch", max_velocity_for_switch_);
  this->get_parameter("stop_velocity_threshold", stop_velocity_threshold_);
  this->get_parameter("stop_timeout", stop_timeout_);

  // ============================================
  // Subscribers
  // ============================================
  stair_detected_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/stair_detected",
    10,
    std::bind(&NavigationModeManager::stairDetectedCallback, this, std::placeholders::_1));

  navigation_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/navigation_goal",
    10,
    std::bind(&NavigationModeManager::navigationGoalCallback, this, std::placeholders::_1));

  odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/utlidar/robot_odom",
    10,
    std::bind(&NavigationModeManager::odometryCallback, this, std::placeholders::_1));

  battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery_state",
    10,
    std::bind(&NavigationModeManager::batteryCallback, this, std::placeholders::_1));

  // ============================================
  // Publishers
  // ============================================
  stair_mode_active_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    "/stair_mode_active", 10);

  nav2_mode_active_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    "/nav2_mode_active", 10);

  mode_transition_status_pub_ = this->create_publisher<std_msgs::msg::String>(
    "/mode_transition_status", 10);

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10);

  // ============================================
  // Services
  // ============================================
  switch_to_stair_mode_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/switch_to_stair_mode",
    std::bind(&NavigationModeManager::switchToStairModeCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  switch_to_nav2_mode_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/switch_to_nav2_mode",
    std::bind(&NavigationModeManager::switchToNav2ModeCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  // ============================================
  // Transition timer (monitoring)
  // ============================================
  transition_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&NavigationModeManager::transitionTimerCallback, this));

  // Initialize and publish default states
  publishNav2ModeActive(true);
  publishStairModeActive(false);
  publishTransitionStatus("idle - NAV2 mode active");

  RCLCPP_INFO(this->get_logger(), "NavigationModeManager initialized");
  RCLCPP_INFO(this->get_logger(), "  stair_approach_distance: %.2f m", stair_approach_distance_);
  RCLCPP_INFO(this->get_logger(), "  transition_timeout: %.2f s", transition_timeout_);
  RCLCPP_INFO(this->get_logger(), "  min_battery_for_stairs: %.1f%%", min_battery_for_stairs_);
}

NavigationModeManager::~NavigationModeManager()
{
  RCLCPP_INFO(this->get_logger(), "NavigationModeManager shutting down");
}

// ============================================
// Mode Transition Logic
// ============================================

void NavigationModeManager::transitionToStairMode()
{
  if (transition_state_ != TransitionState::IDLE)
  {
    RCLCPP_WARN(this->get_logger(), "Transition already in progress, ignoring request");
    return;
  }

  if (current_mode_ == NavigationMode::RL_STAIR)
  {
    RCLCPP_WARN(this->get_logger(), "Already in RL_STAIR mode");
    return;
  }

  // Safety check: velocity
  if (!isVelocitySafe())
  {
    RCLCPP_WARN(this->get_logger(), "Velocity too high for safe transition (%.3f m/s)", current_velocity_);
    publishTransitionStatus("transition_aborted - velocity too high");
    return;
  }

  // Safety check: battery
  if (!isBatterySufficient())
  {
    RCLCPP_WARN(this->get_logger(), "Battery too low for stair climbing (%.1f%%)", battery_percentage_);
    publishTransitionStatus("transition_aborted - battery too low");
    return;
  }

  // Start transition
  previous_mode_ = current_mode_;
  transition_state_ = TransitionState::NAV2_TO_STAIR;
  transition_start_time_ = this->now();

  RCLCPP_INFO(this->get_logger(), "Starting NAV2 -> RL_STAIR transition");

  // Step 1: Stop Nav2 controller by publishing zero velocity
  publishZeroVelocity();
  publishTransitionStatus("transition_active - stopping Nav2 controller");

  // Wait for robot to stop, then proceed
  if (waitForRobotStop(stop_timeout_))
  {
    completeNav2ToStairTransition();
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Robot did not stop within timeout, reverting");
    revertTransition();
  }
}

void NavigationModeManager::completeNav2ToStairTransition()
{
  if (transition_state_ != TransitionState::NAV2_TO_STAIR)
  {
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Robot stopped, completing NAV2 -> RL_STAIR transition");

  // Step 5: Publish stair_mode_active = true
  publishStairModeActive(true);
  publishNav2ModeActive(false);
  publishTransitionStatus("transition_complete - RL_STAIR mode active");

  // Update state
  current_mode_ = NavigationMode::RL_STAIR;
  resetTransitionState();

  RCLCPP_INFO(this->get_logger(), "Transition complete: Now in RL_STAIR mode");
}

void NavigationModeManager::transitionToNav2Mode()
{
  if (transition_state_ != TransitionState::IDLE)
  {
    RCLCPP_WARN(this->get_logger(), "Transition already in progress, ignoring request");
    return;
  }

  if (current_mode_ == NavigationMode::NAV2)
  {
    RCLCPP_WARN(this->get_logger(), "Already in NAV2 mode");
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Starting RL_STAIR -> NAV2 transition");

  // Start transition
  previous_mode_ = current_mode_;
  transition_state_ = TransitionState::STAIR_TO_NAV2;
  transition_start_time_ = this->now();

  // Step 1: Send zero velocity to RL controller
  publishZeroVelocity();
  publishTransitionStatus("transition_active - stopping RL controller");

  // Wait for robot to stop
  if (waitForRobotStop(stop_timeout_))
  {
    completeStairToNav2Transition();
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Robot did not stop within timeout, reverting");
    revertTransition();
  }
}

void NavigationModeManager::completeStairToNav2Transition()
{
  if (transition_state_ != TransitionState::STAIR_TO_NAV2)
  {
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Robot stopped, completing RL_STAIR -> NAV2 transition");

  // Step 4: Publish stair_mode_active = false
  publishStairModeActive(false);
  publishNav2ModeActive(true);
  publishTransitionStatus("transition_complete - NAV2 mode active");

  // Update state
  current_mode_ = NavigationMode::NAV2;
  resetTransitionState();

  RCLCPP_INFO(this->get_logger(), "Transition complete: Now in NAV2 mode");
}

void NavigationModeManager::revertTransition()
{
  RCLCPP_WARN(this->get_logger(), "Reverting transition to previous mode");

  // Stop robot
  publishZeroVelocity();

  // Reset to previous mode
  current_mode_ = previous_mode_;

  // Update publishers based on previous mode
  if (previous_mode_ == NavigationMode::NAV2)
  {
    publishNav2ModeActive(true);
    publishStairModeActive(false);
    publishTransitionStatus("reverted - NAV2 mode active");
  }
  else
  {
    publishNav2ModeActive(false);
    publishStairModeActive(true);
    publishTransitionStatus("reverted - RL_STAIR mode active");
  }

  resetTransitionState();
}

void NavigationModeManager::resetTransitionState()
{
  transition_state_ = TransitionState::IDLE;
}

// ============================================
// Safety Checks
// ============================================

bool NavigationModeManager::isVelocitySafe(double max_velocity) const
{
  return std::abs(current_velocity_) < max_velocity;
}

bool NavigationModeManager::isBatterySufficient() const
{
  return battery_percentage_ >= min_battery_for_stairs_;
}

bool NavigationModeManager::waitForRobotStop(double timeout)
{
  rclcpp::Time start_time = this->now();

  while (rclcpp::ok() && transition_state_ != TransitionState::IDLE)
  {
    rclcpp::Duration elapsed = this->now() - start_time;
    if (elapsed.seconds() > timeout)
    {
      RCLCPP_WARN(this->get_logger(), "Timeout waiting for robot to stop");
      return false;
    }

    if (std::abs(current_velocity_) < stop_velocity_threshold_)
    {
      RCLCPP_INFO(this->get_logger(), "Robot stopped (velocity: %.3f m/s)", current_velocity_);
      return true;
    }

    // Sleep to avoid busy waiting
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  return false;
}

bool NavigationModeManager::isTransitionTimeoutExceeded() const
{
  if (transition_state_ == TransitionState::IDLE)
  {
    return false;
  }

  rclcpp::Duration elapsed = this->now() - transition_start_time_;
  return elapsed.seconds() > transition_timeout_;
}

// ============================================
// Callbacks
// ============================================

void NavigationModeManager::stairDetectedCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  stair_detected_ = msg->data;

  RCLCPP_DEBUG(this->get_logger(), "Stair detected: %s", stair_detected_ ? "true" : "false");

  // Handle transition based on current mode and stair detection
  if (stair_detected_ && current_mode_ == NavigationMode::NAV2 && transition_state_ == TransitionState::IDLE)
  {
    RCLCPP_INFO(this->get_logger(), "Stair detected while in NAV2 mode, initiating transition");
    transitionToStairMode();
  }
  else if (!stair_detected_ && current_mode_ == NavigationMode::RL_STAIR && transition_state_ == TransitionState::IDLE)
  {
    RCLCPP_INFO(this->get_logger(), "Stair cleared while in RL_STAIR mode, initiating transition");
    transitionToNav2Mode();
  }
}

void NavigationModeManager::navigationGoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  current_goal_ = *msg;

  RCLCPP_DEBUG(this->get_logger(), "Navigation goal received: (%.2f, %.2f)",
               msg->pose.position.x, msg->pose.position.y);
}

void NavigationModeManager::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  // Calculate velocity magnitude from odometry
  double vx = msg->twist.twist.linear.x;
  double vy = msg->twist.twist.linear.y;
  current_velocity_ = std::sqrt(vx * vx + vy * vy);

  // Store stair entrance pose when stair is first detected
  if (stair_detected_ && !stair_confirmed_)
  {
    stair_entrance_pose_.header = msg->header;
    stair_entrance_pose_.pose = msg->pose.pose;
    stair_confirmed_ = true;
  }
}

void NavigationModeManager::batteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
  if (msg->percentage >= 0.0)  // Valid battery reading
  {
    battery_percentage_ = msg->percentage;
  }
}

void NavigationModeManager::switchToStairModeCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;  // Unused

  if (current_mode_ == NavigationMode::RL_STAIR)
  {
    response->success = true;
    response->message = "Already in RL_STAIR mode";
    return;
  }

  if (!isBatterySufficient())
  {
    response->success = false;
    response->message = "Battery too low for stair climbing";
    return;
  }

  if (!isVelocitySafe())
  {
    response->success = false;
    response->message = "Robot moving too fast, must stop first";
    return;
  }

  transitionToStairMode();

  response->success = true;
  response->message = "Transition to RL_STAIR mode initiated";
}

void NavigationModeManager::switchToNav2ModeCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;  // Unused

  if (current_mode_ == NavigationMode::NAV2)
  {
    response->success = true;
    response->message = "Already in NAV2 mode";
    return;
  }

  transitionToNav2Mode();

  response->success = true;
  response->message = "Transition to NAV2 mode initiated";
}

// ============================================
// Publishers
// ============================================

void NavigationModeManager::publishStairModeActive(bool active)
{
  auto msg = std_msgs::msg::Bool();
  msg.data = active;
  stair_mode_active_pub_->publish(msg);
}

void NavigationModeManager::publishNav2ModeActive(bool active)
{
  auto msg = std_msgs::msg::Bool();
  msg.data = active;
  nav2_mode_active_pub_->publish(msg);
}

void NavigationModeManager::publishTransitionStatus(const std::string& status)
{
  auto msg = std_msgs::msg::String();
  msg.data = status;
  mode_transition_status_pub_->publish(msg);
}

void NavigationModeManager::publishZeroVelocity()
{
  auto cmd = geometry_msgs::msg::Twist();
  cmd.linear.x = 0.0;
  cmd.linear.y = 0.0;
  cmd.linear.z = 0.0;
  cmd.angular.x = 0.0;
  cmd.angular.y = 0.0;
  cmd.angular.z = 0.0;
  cmd_vel_pub_->publish(cmd);
}

// ============================================
// Timer Callback
// ============================================

void NavigationModeManager::transitionTimerCallback()
{
  // Check for transition timeout
  if (isTransitionTimeoutExceeded())
  {
    RCLCPP_ERROR(this->get_logger(), "Transition timeout exceeded (> %.1f s)", transition_timeout_);
    publishTransitionStatus("transition_timeout - reverting to previous mode");
    revertTransition();
  }
}

// ============================================
// Accessors
// ============================================

NavigationMode NavigationModeManager::getCurrentMode() const
{
  return current_mode_;
}

bool NavigationModeManager::isTransitioning() const
{
  return transition_state_ != TransitionState::IDLE;
}

}  // namespace unitree_go2_nav_humble

// ============================================
// Main
// ============================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<unitree_go2_nav_humble::NavigationModeManager>();

  RCLCPP_INFO(node->get_logger(), "Starting NavigationModeManager node...");
  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}