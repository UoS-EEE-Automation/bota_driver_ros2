#!/bin/bash

# Don't exit on error - continue with other commands
# set -e  # commented out

echo "=== Removing EtherCAT Network Capabilities ==="
echo

# Detect ROS2 distro dynamically
ROS_DISTRO=$(ls /opt/ros/ | head -n1)
echo "Detected ROS2 distribution: $ROS_DISTRO"

# Get the workspace root dynamically from script location
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
echo "Workspace root: ${WORKSPACE_ROOT}"
echo

# Remove the ROS2 library path and the bota_driver library path to the system library configuration
echo "Removing ROS2 library configuration..."
sudo rm /etc/ld.so.conf.d/ros2_${ROS_DISTRO}.conf || true
sudo rm /etc/ld.so.conf.d/bota_driver.conf || true

# Update the library cache
echo "Updating library cache..."
sudo ldconfig || true

echo "Removing capabilities from bota driver binaries ..."

# Remove the necessary capabilities for the bota_driver_node binary
sudo setcap -r ${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_node || true
echo "Removed capabilities from bota_driver_node"

# Remove the necessary capabilities for the bota_driver_lcnode binary
sudo setcap -r ${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_lcnode || true
echo "Removed capabilities from bota_driver_lcnode"

# Remove the necessary capabilities for the bota_ft_sensor hardware interface -> ros2_control_node binary
if [ -f "/opt/ros/${ROS_DISTRO}/lib/controller_manager/ros2_control_node" ]; then
    sudo setcap -r /opt/ros/${ROS_DISTRO}/lib/controller_manager/ros2_control_node || true
    echo "Removed capabilities for ros2_control_node"
else
    echo "ros2_control_node not found, skipping capability removal"
fi

echo "=== EtherCAT network capabilities removal completed! ==="


