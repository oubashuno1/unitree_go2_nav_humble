#!/bin/bash
# =============================================================================
# Switch Navigation Mode Script
# =============================================================================
# Purpose: Manually switch between Nav2 and RL stair navigation modes
# Usage: ./switch_navigation_mode.sh stair   # Switch to RL stair navigation
#        ./switch_navigation_mode.sh nav2     # Switch to Nav2 mode
# =============================================================================

set -e

# Color codes for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Script directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_NAME="unitree_go2_nav_humble"

# Service names
SWITCH_TO_STAIR_SERVICE="/switch_to_stair_mode"
SWITCH_TO_NAV2_SERVICE="/switch_to_nav2_mode"

# Usage function
usage() {
    echo "Usage: $0 {stair|nav2}"
    echo ""
    echo "Commands:"
    echo "  stair    Switch to RL stair navigation mode"
    echo "  nav2     Switch to Nav2 standard navigation mode"
    echo ""
    echo "Examples:"
    echo "  $0 stair    # Enable stair climbing mode"
    echo "  $0 nav2     # Return to standard Nav2 navigation"
}

# Check if ROS2 is sourced
check_ros2() {
    if [ -z "$ROS_DISTRO" ]; then
        echo -e "${RED}Error: ROS2 environment not found!${NC}"
        echo -e "${YELLOW}Please source ROS2 Humble:${NC}"
        echo -e "  source /opt/ros/humble/setup.bash"
        exit 1
    fi
}

# Check if required services exist
check_services() {
    echo -e "${YELLOW}Checking for navigation mode services...${NC}"

    # Give ROS2 time to discover services
    sleep 1

    # Check for stair mode service
    if ! ros2 service list 2>/dev/null | grep -q "$SWITCH_TO_STAIR_SERVICE"; then
        echo -e "${RED}Error: $SWITCH_TO_STAIR_SERVICE service not found!${NC}"
        echo -e "${YELLOW}Is navigation_mode_manager node running?${NC}"
        echo -e "${YELLOW}Try launching stair_navigation.launch.py${NC}"
        exit 1
    fi

    echo -e "${GREEN}$SWITCH_TO_STAIR_SERVICE service found${NC}"

    # Check for Nav2 mode service
    if ! ros2 service list 2>/dev/null | grep -q "$SWITCH_TO_NAV2_SERVICE"; then
        echo -e "${RED}Error: $SWITCH_TO_NAV2_SERVICE service not found!${NC}"
        echo -e "${YELLOW}Is navigation_mode_manager node running?${NC}"
        exit 1
    fi

    echo -e "${GREEN}$SWITCH_TO_NAV2_SERVICE service found${NC}"
}

# Switch to stair mode
switch_to_stair() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Switching to Stair Navigation Mode${NC}"
    echo -e "${BLUE}========================================${NC}"
    echo ""

    echo -e "${YELLOW}Calling service: $SWITCH_TO_STAIR_SERVICE${NC}"

    ros2 service call "$SWITCH_TO_STAIR_SERVICE" std_srvs/srv/Empty {}

    if [ $? -eq 0 ]; then
        echo ""
        echo -e "${GREEN}Successfully switched to stair navigation mode${NC}"
        echo -e "${GREEN}RL stair navigation is now active${NC}"
    else
        echo ""
        echo -e "${RED}Failed to switch to stair mode${NC}"
        exit 1
    fi
}

# Switch to Nav2 mode
switch_to_nav2() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Switching to Nav2 Navigation Mode${NC}"
    echo -e "${BLUE}========================================${NC}"
    echo ""

    echo -e "${YELLOW}Calling service: $SWITCH_TO_NAV2_SERVICE${NC}"

    ros2 service call "$SWITCH_TO_NAV2_SERVICE" std_srvs/srv/Empty {}

    if [ $? -eq 0 ]; then
        echo ""
        echo -e "${GREEN}Successfully switched to Nav2 navigation mode${NC}"
        echo -e "${GREEN}Standard navigation is now active${NC}"
    else
        echo ""
        echo -e "${RED}Failed to switch to Nav2 mode${NC}"
        exit 1
    fi
}

# Main script
main() {
    # Check for help argument
    if [ "$1" == "-h" ] || [ "$1" == "--help" ]; then
        usage
        exit 0
    fi

    # Check for mode argument
    if [ -z "$1" ]; then
        echo -e "${RED}Error: No mode specified!${NC}"
        echo ""
        usage
        exit 1
    fi

    MODE="$1"

    # Validate mode
    if [ "$MODE" != "stair" ] && [ "$MODE" != "nav2" ]; then
        echo -e "${RED}Error: Invalid mode '$MODE'!${NC}"
        echo ""
        usage
        exit 1
    fi

    # Check ROS2 environment
    check_ros2

    # Check for required services
    check_services

    # Perform the switch
    case "$MODE" in
        stair)
            switch_to_stair
            ;;
        nav2)
            switch_to_nav2
            ;;
    esac
}

# Run main function
main "$@"