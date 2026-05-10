#!/bin/bash
# =============================================================================
# Test Stair Detector Script
# =============================================================================
# Purpose: Launch only the stair_detector node for standalone testing
# Usage: ./test_stair_detector.sh
# =============================================================================

set -e

# Color codes for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}  Stair Detector Standalone Test${NC}"
echo -e "${GREEN}========================================${NC}"

# Check if ROS2 is sourced
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}Error: ROS2 environment not found!${NC}"
    echo -e "${YELLOW}Please source ROS2 Humble:${NC}"
    echo -e "  source /opt/ros/humble/setup.bash"
    exit 1
fi

# Check for required packages
echo -e "${YELLOW}Checking dependencies...${NC}"

if ! ros2 pkg list | grep -q "unitree_go2_nav_humble"; then
    echo -e "${RED}Error: unitree_go2_nav_humble package not found!${NC}"
    echo -e "${YELLOW}Please build the package:${NC}"
    echo -e "  colcon build --packages-select unitree_go2_nav_humble"
    exit 1
fi

echo -e "${GREEN}Dependencies OK${NC}"

# Check if stair_detector executable exists
if ! ros2 pkg executables unitree_go2_nav_humble 2>/dev/null | grep -q "stair_detector"; then
    echo -e "${RED}Error: stair_detector executable not found!${NC}"
    echo -e "${YELLOW}Please rebuild the package:${NC}"
    echo -e "  colcon build --packages-select unitree_go2_nav_humble"
    exit 1
fi

echo -e "${GREEN}stair_detector executable found${NC}"

# Check if required topics are available
echo -e "${YELLOW}Checking required topics...${NC}"

# Check for point cloud topic
if ros2 topic list 2>/dev/null | grep -q "/utlidar/cloud_deskewed"; then
    echo -e "${GREEN}/utlidar/cloud_deskewed topic available${NC}"
else
    echo -e "${YELLOW}Warning: /utlidar/cloud_deskewed topic not found${NC}"
    echo -e "${YELLOW}Stair detector may not receive any data${NC}"
fi

# Launch stair_detector node
echo -e "${GREEN}Launching stair_detector node...${NC}"
echo -e "${YELLOW}Press Ctrl+C to stop${NC}"
echo ""

# Run the stair detector with screen output
ros2 run unitree_go2_nav_humble stair_detector --ros-args \
    -r /utlidar/cloud_deskewed:=/utlidar/cloud_deskewed \
    -r /stair_detection:=/stair_detection

echo ""
echo -e "${GREEN}Stair detector stopped${NC}"