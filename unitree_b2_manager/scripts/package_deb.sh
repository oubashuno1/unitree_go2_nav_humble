#!/bin/bash
# Script to package unitree_b2_manager into a .deb file
# Usage: ./src/unitree_b2_manager/scripts/package_deb.sh
# Run this on a Linux machine (or WSL) with ROS 2 installed.

set -e

PKG_NAME="unitree_b2_manager"
VERSION="0.0.1"
# Default architecture, detect automatically
ARCH_NATIVE=$(uname -m)
if [ "$ARCH_NATIVE" = "x86_64" ]; then
    ARCH="amd64"
elif [ "$ARCH_NATIVE" = "aarch64" ]; then
    ARCH="arm64"
else
    ARCH="$ARCH_NATIVE"
fi

ROS_DISTRO=${ROS_DISTRO:-humble} # Default to humble if not set

echo "Packaging $PKG_NAME version $VERSION for $ARCH (ROS $ROS_DISTRO)..."

# Determine Workspace Root
# Assuming script is run from workspace root, or src/package/scripts
if [ -d "src/$PKG_NAME" ]; then
    WS_ROOT="."
elif [ -d "../$PKG_NAME" ] && [ -f "../$PKG_NAME/package.xml" ]; then
    WS_ROOT="../.."
else
    echo "Error: Please run this script from the workspace root (where src/ folder is)."
    exit 1
fi

cd $WS_ROOT

INSTALL_DIR="install_packaging"
rm -rf $INSTALL_DIR
mkdir -p $INSTALL_DIR

echo "Building package and its dependencies..."
# Build with merge-install for simpler structure
# Use --packages-up-to to include dependencies like rmf_fleet_msgs in the build
colcon build \
    --packages-up-to $PKG_NAME \
    --merge-install \
    --install-base $INSTALL_DIR \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

if [ $? -ne 0 ]; then
    echo "Build failed!"
    exit 1
fi

# Prepare Debian package structure
DEB_BUILD_DIR="deb_dist"
PKG_BUILD_DIR="$DEB_BUILD_DIR/${PKG_NAME}_${VERSION}_${ARCH}"
rm -rf $DEB_BUILD_DIR
mkdir -p $PKG_BUILD_DIR/DEBIAN
mkdir -p $PKG_BUILD_DIR/opt/unitree/$PKG_NAME

# Copy installed files to /opt/unitree/unitree_b2_manager
cp -r $INSTALL_DIR/* $PKG_BUILD_DIR/opt/unitree/$PKG_NAME/

# Create control file
# Note: Dependencies are approximate. Adjust as needed.
# If rmf_fleet_msgs is not installed via apt, you may need to bundle its libs or remove it from Depends.
cat > $PKG_BUILD_DIR/DEBIAN/control <<EOF
Package: unitree-b2-manager
Version: $VERSION
Section: robotics
Priority: optional
Architecture: $ARCH
Depends: libc6, libstdc++6, ros-$ROS_DISTRO-rclcpp, ros-$ROS_DISTRO-std-msgs, ros-$ROS_DISTRO-geometry-msgs, ros-$ROS_DISTRO-tf2, ros-$ROS_DISTRO-tf2-ros, ros-$ROS_DISTRO-rmw-cyclonedds-cpp
Maintainer: User <user@example.com>
Description: RMF Fleet Manager for Unitree B2 Robot
 This package provides the fleet adapter for Unitree B2.
 It includes the unitree_sdk2 libraries.
 Installed to /opt/unitree/$PKG_NAME
EOF

# Create postinst script
cat > $PKG_BUILD_DIR/DEBIAN/postinst <<EOF
#!/bin/bash
set -e
# Link to /usr/bin for easier access (optional)
ln -sf /opt/unitree/$PKG_NAME/lib/$PKG_NAME/$PKG_NAME /usr/local/bin/$PKG_NAME
echo "Installed $PKG_NAME to /opt/unitree/$PKG_NAME"
echo "You can source /opt/unitree/$PKG_NAME/setup.bash to use it."
EOF
chmod 755 $PKG_BUILD_DIR/DEBIAN/postinst

# Create prerm script
cat > $PKG_BUILD_DIR/DEBIAN/prerm <<EOF
#!/bin/bash
set -e
rm -f /usr/local/bin/$PKG_NAME
echo "Removed symlink /usr/local/bin/$PKG_NAME"
EOF
chmod 755 $PKG_BUILD_DIR/DEBIAN/prerm

# Build .deb
dpkg-deb --build $PKG_BUILD_DIR

echo "------------------------------------------------"
echo "Package created successfully!"
echo "File: $PKG_BUILD_DIR.deb"
echo "------------------------------------------------"
