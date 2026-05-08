#!/bin/bash
# Save RTAB-Map generated occupancy grid to PGM + YAML format for RMF
# Usage: ./save_map.sh [output_directory] [map_name]
#
# Example:
#   ./save_map.sh ~/maps my_office_map
#
# This will create:
#   ~/maps/my_office_map.pgm
#   ~/maps/my_office_map.yaml

OUTPUT_DIR="${1:-$(pwd)/maps}"
MAP_NAME="${2:-rtabmap_map}"

# Create output directory if it doesn't exist
mkdir -p "$OUTPUT_DIR"

echo "========================================"
echo "Saving RTAB-Map Occupancy Grid"
echo "========================================"
echo "Output directory: $OUTPUT_DIR"
echo "Map name: $MAP_NAME"
echo ""
echo "Prerequisites:"
echo "  1. RTAB-Map SLAM must be running (mapping.launch.py)"
echo "  2. /map topic must be publishing OccupancyGrid"
echo ""

# Check if /map topic exists
if ! ros2 topic list | grep -q "^/map$"; then
    echo "ERROR: /map topic not found!"
    echo "Make sure RTAB-Map is running with occupancy grid enabled."
    exit 1
fi

echo "Found /map topic. Saving map..."
echo ""

# Use Nav2 map_saver to save the map
ros2 run nav2_map_server map_saver_cli \
    -f "${OUTPUT_DIR}/${MAP_NAME}" \
    --ros-args -p use_sim_time:=false

if [ $? -eq 0 ]; then
    echo ""
    echo "========================================"
    echo "Map saved successfully!"
    echo "========================================"
    echo "Files created:"
    echo "  - ${OUTPUT_DIR}/${MAP_NAME}.pgm"
    echo "  - ${OUTPUT_DIR}/${MAP_NAME}.yaml"
    echo ""
    echo "Next steps for RMF:"
    echo "  1. Copy the .pgm and .yaml files to your RMF building config"
    echo "  2. Reference in building.yaml: maps: - name: <level> map: ${MAP_NAME}.yaml"
    echo "  3. Create nav_graphs using traffic-editor or RMF tools"
else
    echo ""
    echo "ERROR: Failed to save map"
    exit 1
fi
