#!/bin/bash
# =============================================================================
# Install RL Dependencies Script
# =============================================================================
# Purpose: Install all dependencies required for RL stair navigation
# Usage: ./install_rl_dependencies.sh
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
echo -e "${CYAN}  RL Stair Navigation Dependencies Installer${NC}"
echo -e "${CYAN}================================================${NC}"
echo ""

# Configuration
INSTALL_DIR="${HOME}/go2-rl-workspace"
RSL_RL_REPO="https://github.com/NVIDIA-Omniverse IsaacLab.git"
RSL_RL_BRANCH="main"
GO2_DEPLOY_REPO="https://github.com/unitreerobotics/go2-sim2real-deploy.git"

# Check if running as root
if [ "$EUID" -eq 0 ]; then
    echo -e "${YELLOW}Warning: Running as root. This is not recommended.${NC}"
    echo -e "${YELLOW}Some installations may fail due to permission issues.${NC}"
    echo ""
fi

# Check if ROS2 is sourced
check_ros2() {
    echo -e "${YELLOW}Checking ROS2 environment...${NC}"
    if [ -z "$ROS_DISTRO" ]; then
        echo -e "${RED}Error: ROS2 environment not found!${NC}"
        echo -e "${YELLOW}Please source ROS2 Humble first:${NC}"
        echo -e "  source /opt/ros/humble/setup.bash"
        return 1
    fi
    echo -e "${GREEN}ROS2 environment found: $ROS_DISTRO${NC}"
    return 0
}

# Check for CUDA
check_cuda() {
    echo -e "${YELLOW}Checking CUDA...${NC}"
    if command -v nvidia-smi &> /dev/null; then
        CUDA_VERSION=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -1)
        echo -e "${GREEN}CUDA detected: $CUDA_VERSION${NC}"
        return 0
    else
        echo -e "${YELLOW}Warning: CUDA not detected${NC}"
        echo -e "${YELLOW}PyTorch with CUDA support may not be installed${NC}"
        return 1
    fi
}

# Install system dependencies
install_system_deps() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Installing System Dependencies${NC}"
    echo -e "${BLUE}========================================${NC}"

    if command -v apt-get &> /dev/null; then
        echo -e "${YELLOW}Updating package lists...${NC}"
        sudo apt-get update -qq

        echo -e "${YELLOW}Installing system packages...${NC}"
        sudo apt-get install -y \
            python3-pip \
            python3-dev \
            python3-venv \
            libgl1-mesa-glx \
            libglib2.0-0 \
            curl \
            git \
            wget \
            vim \
            htop \
            tmux

        echo -e "${GREEN}System dependencies installed${NC}"
    else
        echo -e "${RED}Error: apt-get not found. Cannot install system dependencies.${NC}"
        return 1
    fi
}

# Install PyTorch
install_pytorch() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Installing PyTorch${NC}"
    echo -e "${BLUE}========================================${NC}"

    # Check if already installed
    if python3 -c "import torch; print(f'PyTorch version: {torch.__version__}')" 2>/dev/null; then
        echo -e "${GREEN}PyTorch already installed${NC}"
        return 0
    fi

    echo -e "${YELLOW}Installing PyTorch with CUDA support...${NC}"

    # Create virtual environment if requested
    if [ "$USE_VENV" == "true" ]; then
        python3 -m venv "${INSTALL_DIR}/venv"
        source "${INSTALL_DIR}/venv/bin/activate"
        PIP_CMD="${INSTALL_DIR}/venv/bin/pip"
    else
        PIP_CMD="pip3"
    fi

    # Install PyTorch
    pip3 install --upgrade pip
    pip3 install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu118

    echo -e "${GREEN}PyTorch installed${NC}"
}

# Install rsl_rl_lib
install_rsl_rl() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Installing rsl_rl_lib${NC}"
    echo -e "${BLUE}========================================${NC}"

    # Check if already installed
    if [ -d "${INSTALL_DIR}/rsl_rl_lib" ]; then
        echo -e "${GREEN}rsl_rl_lib already installed at ${INSTALL_DIR}/rsl_rl_lib${NC}"
        return 0
    fi

    echo -e "${YELLOW}Cloning rsl_rl_lib...${NC}"
    mkdir -p "${INSTALL_DIR}"
    git clone https://github.com/NVIDIA-Omniverse/rsl_rl_lib.git "${INSTALL_DIR}/rsl_rl_lib"
    cd "${INSTALL_DIR}/rsl_rl_lib"
    git checkout "${RSL_RL_BRANTH}" 2>/dev/null || true

    echo -e "${YELLOW}Installing rsl_rl_lib...${NC}"
    pip3 install -e .

    echo -e "${GREEN}rsl_rl_lib installed${NC}"
}

# Clone go2-sim2real-deploy
install_go2_deploy() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Installing go2-sim2real-deploy${NC}"
    echo -e "${BLUE}========================================${NC}"

    DEPLOY_DIR="${INSTALL_DIR}/go2-sim2real-deploy"

    # Check if already installed
    if [ -d "$DEPLOY_DIR" ]; then
        echo -e "${GREEN}go2-sim2real-deploy already installed at $DEPLOY_DIR${NC}"
        echo -e "${YELLOW}Updating...${NC}"
        cd "$DEPLOY_DIR"
        git pull
    else
        echo -e "${YELLOW}Cloning go2-sim2real-deploy...${NC}"
        mkdir -p "${INSTALL_DIR}"
        git clone "${GO2_DEPLOY_REPO}" "$DEPLOY_DIR"
    fi

    echo -e "${GREEN}go2-sim2real-deploy installed${NC}"
}

# Install CycloneDDS
install_cyclonedds() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Installing CycloneDDS${NC}"
    echo -e "${BLUE}========================================${NC}"

    # Check if already installed via ROS2
    if [ -d "/opt/ros/humble/share/cyclonedds" ]; then
        echo -e "${GREEN}CycloneDDS already installed via ROS2${NC}"
        return 0
    fi

    # Check for existing installation
    if [ -d "${INSTALL_DIR}/cyclonedds" ]; then
        echo -e "${GREEN}CycloneDDS source already at ${INSTALL_DIR}/cyclonedds${NC}"
        return 0
    fi

    echo -e "${YELLOW}Cloning CycloneDDS...${NC}"
    mkdir -p "${INSTALL_DIR}"
    cd "${INSTALL_DIR}"
    git clone https://github.com/eclipse-cyclonedds/cyclonedds.git cyclonedds
    cd cyclonedds
    mkdir build && cd build
    cmake .. -DCMAKE_INSTALL_PREFIX=/usr/local
    make -j$(nproc)
    sudo make install

    echo -e "${GREEN}CycloneDDS installed${NC}"
}

# Set environment variables
set_env_vars() {
    echo -e "${BLUE}========================================${NC}"
    echo -e "${BLUE}  Setting Environment Variables${NC}"
    echo -e "${BLUE}========================================${NC}"

    ENV_FILE="${HOME}/.bashrc_rl"

    cat >> "${ENV_FILE}" << 'EOF'

# =============================================================================
# RL Stair Navigation Environment Variables
# =============================================================================

# RL Workspace
export RL_WORKSPACE="${HOME}/go2-rl-workspace"
export GO2_DEPLOY_DIR="${HOME}/go2-rl-workspace/go2-sim2real-deploy"

# PyTorch CUDA settings
export CUDA_VISIBLE_DEVICES=0

# CycloneDDS configuration
export CYCLONEDDS_URI=file://${HOME}/.ros/cyclonedds.xml

# Python path
export PYTHONPATH="${RL_WORKSPACE}/rsl_rl_lib:${PYTHONPATH}"

# ROS2 settings for RL
export RMW_IMPLEMENTATION=cyclonedds

EOF

    echo -e "${GREEN}Environment variables written to ${ENV_FILE}${NC}"
    echo -e "${YELLOW}To apply, run:${NC}"
    echo -e "  source ${ENV_FILE}"
    echo ""
    echo -e "${YELLOW}Or add to your ~/.bashrc:${NC}"
    echo -e "  echo 'source ${ENV_FILE}' >> ~/.bashrc"
}

# Print summary
print_summary() {
    echo ""
    echo -e "${CYAN}================================================${NC}"
    echo -e "${CYAN}  Installation Complete${NC}"
    echo -e "${CYAN}================================================${NC}"
    echo ""
    echo -e "${GREEN}Installation directory: ${INSTALL_DIR}${NC}"
    echo ""
    echo -e "${YELLOW}Installed components:${NC}"
    echo -e "  - PyTorch with CUDA support"
    echo -e "  - rsl_rl_lib"
    echo -e "  - go2-sim2real-deploy"
    echo -e "  - CycloneDDS"
    echo ""
    echo -e "${YELLOW}Next steps:${NC}"
    echo -e "  1. source ${ENV_FILE}"
    echo -e "  2. Download RL model: ./download_stairs_model.sh"
    echo -e "  3. Test installation: python3 test_rl_stair_navigation.py --mode dummy"
    echo ""
}

# Main installation function
main() {
    # Parse arguments
    USE_VENV="false"
    SKIP_PYTORCH="false"
    SKIP_SYSTEM="false"

    while [[ $# -gt 0 ]]; do
        case $1 in
            --with-venv)
                USE_VENV="true"
                shift
                ;;
            --skip-pytorch)
                SKIP_PYTORCH="true"
                shift
                ;;
            --skip-system)
                SKIP_SYSTEM="true"
                shift
                ;;
            -h|--help)
                echo "Usage: $0 [options]"
                echo ""
                echo "Options:"
                echo "  --with-venv      Install in a Python virtual environment"
                echo "  --skip-pytorch   Skip PyTorch installation"
                echo "  --skip-system    Skip system dependencies"
                echo "  -h, --help       Show this help message"
                exit 0
                ;;
            *)
                echo -e "${RED}Unknown option: $1${NC}"
                exit 1
                ;;
        esac
    done

    # Check prerequisites
    check_ros2 || exit 1
    check_cuda || true

    # Install components
    if [ "$SKIP_SYSTEM" != "true" ]; then
        install_system_deps || exit 1
    fi

    if [ "$SKIP_PYTORCH" != "true" ]; then
        install_pytorch || exit 1
    fi

    install_rsl_rl || exit 1
    install_go2_deploy || exit 1
    install_cyclonedds || true  # Non-critical

    set_env_vars
    print_summary
}

# Run main function
main "$@"