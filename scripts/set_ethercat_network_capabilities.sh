#!/bin/bash

# Exit on error
set -e

echo "=== Setting up EtherCAT Network Capabilities ==="
echo

# Check if setcap is available, install if not
if ! command -v setcap &> /dev/null; then
    echo "setcap not found. Installing libcap2-bin..."
    sudo apt update
    sudo apt install -y libcap2-bin
    echo "libcap2-bin installed successfully"
    echo
else
    echo "setcap is available"
    echo
fi

# Detect ROS2 distro dynamically
ROS_DISTRO=$(ls /opt/ros/ | head -n1)
echo "Found ROS2 distro: ${ROS_DISTRO}"
echo

# Get the workspace root dynamically from script location
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
echo "Workspace root: ${WORKSPACE_ROOT}"
echo

# Add the ROS2 library path and the bota_driver library path to the system library configuration
echo "Configuring library paths..."
echo "/opt/ros/${ROS_DISTRO}/lib" | sudo tee /etc/ld.so.conf.d/ros2_${ROS_DISTRO}.conf > /dev/null
echo "Added ROS2 library path to system configuration"

# Update the library cache
echo "Updating library cache..."
sudo ldconfig
echo "Library cache updated successfully"
echo

echo "Setting network capabilities for bota_driver binaries..."

# Set the necessary capabilities for the bota_driver_node binary
sudo setcap cap_net_raw+ep ${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_node
echo "Set capabilities for bota_driver_node"

# Set the necessary capabilities for the bota_driver_lcnode binary
sudo setcap cap_net_raw+ep ${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_lcnode
echo "Set capabilities for bota_driver_lcnode"

# Set the necessary capabilities for the bota_ft_sensor hardware interface -> ros2_control_node binary
if [ -f "/opt/ros/${ROS_DISTRO}/lib/controller_manager/ros2_control_node" ]; then
    sudo setcap cap_net_raw+ep /opt/ros/${ROS_DISTRO}/lib/controller_manager/ros2_control_node
    echo "Set capabilities for ros2_control_node"
else
    echo "ros2_control_node not found, skipping capability setting"
fi

# Add bota_driver library path to system configuration
BOTA_LIB_PATH="${WORKSPACE_ROOT}/install/bota_driver/lib"
BOTA_CONF_FILE="/etc/ld.so.conf.d/bota_driver.conf"

echo "Adding bota_driver library path to system configuration..."
if echo "${BOTA_LIB_PATH}" | sudo tee "${BOTA_CONF_FILE}" > /dev/null; then
    echo "Added bota_driver library path: ${BOTA_LIB_PATH}"
    
    echo "Updating library cache for bota_driver..."
    if sudo ldconfig; then
        echo "Library cache updated successfully for bota_driver"
    else
        echo "Warning: Failed to update library cache"
    fi
else
    echo "Error: Failed to add bota_driver library path to system configuration"
    exit 1
fi

echo
echo "=== EtherCAT Network Capabilities Setup Complete ==="
