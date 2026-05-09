cmake_minimum_required(VERSION 3.8)
project(unitree_go2_nav_humble)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(unitree_go2_nav_interfaces REQUIRED)
find_package(unitree_api REQUIRED)
find_package(unitree_go REQUIRED)

include_directories(include)

add_executable(odomTfPublisher src/odomTf.cpp)
ament_target_dependencies(odomTfPublisher
  rclcpp geometry_msgs tf2_ros nav_msgs
)

add_executable(navToPose src/navToPose.cpp)
ament_target_dependencies(navToPose
  rclcpp rclcpp_action std_srvs geometry_msgs tf2 tf2_geometry_msgs nav2_msgs unitree_go2_nav_interfaces
)

add_executable(high_level_ctrl src/high_level_ctrl.cpp src/ros2_sport_client.cpp)
ament_target_dependencies(high_level_ctrl
  rclcpp geometry_msgs unitree_api unitree_go unitree_go2_nav_interfaces
)

install(TARGETS
  odomTfPublisher
  navToPose
  high_level_ctrl
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  HUMBLE_BRINGUP.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
