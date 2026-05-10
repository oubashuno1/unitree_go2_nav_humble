#!/bin/bash
# =============================================================================
# Download Stairs Model Script
# =============================================================================
# Purpose: Download pre-trained stairs.pt model from go2-sim2real-deploy
# Usage: ./download_stairs_model.sh
# =============================================================================

set -e

# Color codes for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

echo -e "${CYAN}================================================${NC}"
echo -e "${CYAN}  Download Stairs Model${NC}"
echo -e "${CYAN}================================================${NC}"
echo ""

# Configuration
DEPLOY_REPO="https://github.com/unitreerobotics/go2-sim2real-deploy.git"
DEPLOY_BRANCH="main"
MODEL_PATH="stairs_pt/stairs.pt"
DEST_DIR="${HOME}/go2-rl-workspace/go2-sim2real-deploy"
DEST_FILE="config/stairs.pt"

# Check if ROS2 is sourced
check_ros2() {
    if [ -z "$ROS_DISTRO" ]; then
        echo -e "${YELLOW}Warning: ROS2 environment not found${NC}"
        echo -e "${YELLOW}Some path resolution may not work correctly${NC}"
    else
        echo -e "${GREEN}ROS2 environment: $ROS_DISTRO${NC}"
    fi
}

# Check if model already exists
check_existing() {
    # Check in package config directory
    if [ -f "/home/boco/myProject/go2-edu/unitree_go2_nav_humble/config/stairs.pt" ]; then
        echo -e "${GREEN}Model already exists at /home/boco/myProject/go2-edu/unitree_go2_nav_humble/config/stairs.pt${NC}"
        return 0
    fi

    # Check in ROS package share directory
    if [ -n "$ROS_DISTRO" ]; then
        SHARE_PATH="/opt/ros/${ROS_DISTRO}/share/unitree_go2_nav_humble/config/stairs.pt"
        if [ -f "$SHARE_PATH" ]; then
            echo -e "${GREEN}Model already exists at $SHARE_PATH${NC}"
            return 0
        fi
    fi

    return 1
}

# Clone or update repository
get_deploy_repo() {
    echo -e "${YELLOW}Checking for go2-sim2real-deploy repository...${NC}"

    if [ -d "$DEST_DIR" ]; then
        echo -e "${GREEN}Repository found at $DEST_DIR${NC}"
        echo -e "${YELLOW}Updating repository...${NC}"
        cd "$DEST_DIR"
        git checkout "$DEPLOY_BRANCH" 2>/dev/null || true
        git pull origin "$DEPLOY_BRANCH" 2>/dev/null || true
    else
        echo -e "${YELLOW}Cloning go2-sim2real-deploy repository...${NC}"
        mkdir -p "${DEST_DIR}"
        git clone -b "$DEPLOY_BRANCH" "$DEPLOY_REPO" "$DEST_DIR"
    fi

    echo -e "${GREEN}Repository ready${NC}"
}

# Download model from repository
download_model() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Downloading Stairs Model${NC}"
    echo -e "${BLUE}========================================${NC}"
    echo ""

    MODEL_SOURCE="${DEST_DIR}/${MODEL_PATH}"
    DEST_FULL="/home/boco/myProject/go2-edu/unitree_go2_nav_humble/config/stairs.pt"
    DEST_DIR_PATH="/home/boco/myProject/go2-edu/unitree_go2_nav_humble/config"

    # Check if model exists in repository
    if [ -f "$MODEL_SOURCE" ]; then
        echo -e "${YELLOW}Found model at: $MODEL_SOURCE${NC}"

        # Ensure destination directory exists
        mkdir -p "$DEST_DIR_PATH"

        # Copy model to destination
        echo -e "${YELLOW}Copying model to: $DEST_FULL${NC}"
        cp "$MODEL_SOURCE" "$DEST_FULL"

        if [ $? -eq 0 ]; then
            echo ""
            echo -e "${GREEN}Model downloaded successfully!${NC}"
            echo -e "${GREEN}Location: $DEST_FULL${NC}"

            # Verify file
            if command -v ls &> /dev/null; then
                FILE_SIZE=$(ls -lh "$DEST_FULL" 2>/dev/null | awk '{print $5}')
                echo -e "${GREEN}File size: $FILE_SIZE${NC}"
            fi

            return 0
        else
            echo -e "${RED}Failed to copy model${NC}"
            return 1
        fi
    else
        echo -e "${RED}Model not found in repository${NC}"
        echo -e "${YELLOW}Expected location: $MODEL_SOURCE${NC}"
        echo ""
        echo -e "${YELLOW}The model may not be available in the repository yet.${NC}"
        echo -e "${YELLOW}Please check:${NC}"
        echo -e "  1. Repository URL is correct"
        echo -e "  2. Model path is correct"
        echo -e "  3. Repository branch contains the model"
        return 1
    fi
}

# Try downloading directly from GitHub LFS
download_direct() {
    echo -e "${YELLOW}Trying direct download from GitHub...${NC}"

    RAW_URL="https://raw.githubusercontent.com/unitreerobotics/go2-sim2real-deploy/${DEPLOY_BRANCH}/${MODEL_PATH}"
    DEST_FULL="/home/boco/myProject/go2-edu/unitree_go2_nav_humble/config/stairs.pt"
    DEST_DIR_PATH="/home/boco/myProject/go2-edu/unitree_go2_nav_humble/config"

    mkdir -p "$DEST_DIR_PATH"

    echo -e "${YELLOW}Downloading from: $RAW_URL${NC}"

    if command -v wget &> /dev/null; then
        wget -O "$DEST_FULL" "$RAW_URL" 2>/dev/null
    elif command -v curl &> /dev/null; then
        curl -L -o "$DEST_FULL" "$RAW_URL" 2>/dev/null
    else
        echo -e "${RED}Error: Neither wget nor curl available${NC}"
        return 1
    fi

    if [ -f "$DEST_FULL" ] && [ -s "$DEST_FULL" ]; then
        echo -e "${GREEN}Model downloaded successfully!${NC}"
        FILE_SIZE=$(ls -lh "$DEST_FULL" 2>/dev/null | awk '{print $5}')
        echo -e "${GREEN}Location: $DEST_FULL${NC}"
        echo -e "${GREEN}File size: $FILE_SIZE${NC}"
        return 0
    else
        echo -e "${RED}Direct download failed${NC}"
        rm -f "$DEST_FULL"
        return 1
    fi
}

# Print usage instructions
print_usage() {
    echo ""
    echo -e "${YELLOW}Usage:${NC}"
    echo "  ./download_stairs_model.sh"
    echo ""
    echo -e "${YELLOW}Options:${NC}"
    echo "  --force    Force re-download even if model exists"
    echo "  -h, --help Show this help message"
}

# Main function
main() {
    FORCE_DOWNLOAD=false

    while [[ $# -gt 0 ]]; do
        case $1 in
            --force)
                FORCE_DOWNLOAD=true
                shift
                ;;
            -h|--help)
                print_usage
                exit 0
                ;;
            *)
                echo -e "${RED}Unknown option: $1${NC}"
                print_usage
                exit 1
                ;;
        esac
    done

    # Check for existing model
    if [ "$FORCE_DOWNLOAD" != "true" ]; then
        if check_existing; then
            echo ""
            echo -e "${GREEN}Model already downloaded. Use --force to re-download.${NC}"
            exit 0
        fi
    fi

    # Check prerequisites
    check_ros2

    # Clone repository
    get_deploy_repo

    # Try to download model
    if ! download_model; then
        echo ""
        echo -e "${YELLOW}Trying alternative download method...${NC}"
        if ! download_direct; then
            echo ""
            echo -e "${RED}Failed to download model.${NC}"
            echo -e "${YELLOW}Manual download may be required.${NC}"
            exit 1
        fi
    fi

    echo ""
    echo -e "${GREEN}========================================${NC}"
    echo -e "${GREEN}  Download Complete${NC}"
    echo -e "${GREEN}========================================${NC}"
}

# Run main function
main "$@"