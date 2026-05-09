cmake_minimum_required(VERSION 3.8)
project(unitree_b2_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rmf_fleet_msgs REQUIRED)
find_package(rmf_workcell_msgs REQUIRED)
find_package(rmf_dispenser_msgs REQUIRED)
find_package(rmf_ingestor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rmf_task_msgs REQUIRED)
find_package(unitree_go REQUIRED)

# Unitree SDK 2
if(DEFINED ENV{UNITREE_SDK_PATH})
  set(UNITREE_SDK_PATH "$ENV{UNITREE_SDK_PATH}")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../unitree_sdk2-main")
  set(UNITREE_SDK_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../unitree_sdk2-main")
elseif(EXISTS "/home/boco/go2-edu/unitree_sdk2")
  set(UNITREE_SDK_PATH "/home/boco/go2-edu/unitree_sdk2")
else()
  set(UNITREE_SDK_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../unitree_sdk2-main")
endif()

if(EXISTS "${UNITREE_SDK_PATH}")
  message(STATUS "Found Unitree SDK at ${UNITREE_SDK_PATH}")
  include_directories(${UNITREE_SDK_PATH}/include)
  include_directories(${UNITREE_SDK_PATH}/thirdparty/include)
  include_directories(${UNITREE_SDK_PATH}/thirdparty/include/ddscxx)

  
  # Determine architecture
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(UNITREE_ARCH "aarch64")
  else()
    set(UNITREE_ARCH "x86_64")
  endif()
  
  link_directories(${UNITREE_SDK_PATH}/lib/${UNITREE_ARCH})
  link_directories(${UNITREE_SDK_PATH}/thirdparty/lib/${UNITREE_ARCH})
else()
  message(WARNING "Unitree SDK not found at ${UNITREE_SDK_PATH}. Building without Unitree SDK support (go2_nav2 and c2 models will still work).")
endif()

add_executable(unitree_b2_manager 
  src/main.cpp 
  src/gateway_manager.cpp 
  src/b2_robot.cpp
  src/c2_robot.cpp
  src/go2_robot.cpp
  src/go2_nav2_robot.cpp
)
ament_target_dependencies(unitree_b2_manager
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  std_srvs
  rmf_fleet_msgs
  rmf_workcell_msgs
  rmf_dispenser_msgs
  rmf_ingestor_msgs
  tf2
  tf2_ros
  std_msgs
  yaml-cpp
  unitree_go
)

# Set include directories for the new header files
target_include_directories(unitree_b2_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link Unitree SDK
target_link_libraries(unitree_b2_manager
  unitree_sdk2
  ddsc
  ddscxx
  yaml-cpp
  pthread
  rmf_task_msgs::rmf_task_msgs__rosidl_typesupport_cpp
)

# simulator publisher
add_executable(unitree_b2_state_sim src/sim_sportmodestate.cpp)
target_link_libraries(unitree_b2_state_sim
  unitree_sdk2
  ddsc
  ddscxx
  pthread
)

add_executable(unitree_b2_mock_api_robot src/mock_api_robot.cpp)
target_link_libraries(unitree_b2_mock_api_robot
  unitree_sdk2
  ddsc
  ddscxx
  pthread
)


# Install Unitree SDK shared libraries
if(EXISTS "${UNITREE_SDK_PATH}")
  install(DIRECTORY "${UNITREE_SDK_PATH}/thirdparty/lib/${UNITREE_ARCH}/"
    DESTINATION lib/${PROJECT_NAME}
    FILES_MATCHING PATTERN "*.so*"
  )

  # Set RPATH so we don't need LD_LIBRARY_PATH
  set_target_properties(unitree_b2_manager PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "$ORIGIN"
  )
endif()

install(TARGETS unitree_b2_manager
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS unitree_b2_state_sim
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS unitree_b2_mock_api_robot
  DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY include/
  DESTINATION include
)

install(FILES config.yaml
  DESTINATION share/${PROJECT_NAME})

install(FILES unitree_b2_adapter.launch.py
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/unitree_robot_manager.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/run_state_sim.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
