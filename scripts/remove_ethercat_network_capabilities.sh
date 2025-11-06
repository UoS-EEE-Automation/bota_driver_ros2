#!/bin/bash
#
# remove_ethercat_network_capabilities.sh
#
# This script removes EtherCAT network capabilities and system library
# configurations that were set up by set_ethercat_network_capabilities.sh
#

# Don't exit on error - continue with other commands to clean up as much as possible
# set -e  # commented out

echo "=== Removing EtherCAT Network Capabilities ==="
echo

# --- Detect ROS 2 distro dynamically ---
ROS_DISTRO=$(ls /opt/ros/ | head -n1)
echo "Found ROS2 distro: ${ROS_DISTRO}"
echo

# --- Determine workspace root ---
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "Script directory: ${SCRIPT_DIR}"

# Look for workspace root by searching for colcon workspace markers
WORKSPACE_ROOT="$(realpath "${SCRIPT_DIR}/../..")"

echo "Workspace root: ${WORKSPACE_ROOT}"
echo

# --- Detect build type (symlink vs regular) ---
detect_build_type() {
    local install_executable="${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_node"
    local build_executable="${WORKSPACE_ROOT}/build/bota_driver/bota_driver_node"
    
    if [ -f "${install_executable}" ]; then
        if [ -L "${install_executable}" ]; then
            echo "symlink"
        else
            echo "regular"
        fi
    elif [ -f "${build_executable}" ]; then
        echo "symlink"
    else
        echo "none"
    fi
}

BUILD_TYPE=$(detect_build_type)
echo "Detected build type: ${BUILD_TYPE}"
echo

# --- Remove system library configurations ---
echo "Removing ROS2 library configuration..."
sudo rm -f /etc/ld.so.conf.d/ros2_${ROS_DISTRO}.conf || true
sudo rm -f /etc/ld.so.conf.d/bota_driver.conf || true

echo "Updating library cache..."
sudo ldconfig || true
echo

# --- Remove capabilities from bota_driver binaries ---
if [ "${BUILD_TYPE}" != "none" ]; then
    echo "Removing capabilities from bota driver binaries..."
    
    # Set executable paths based on build type
    if [ "${BUILD_TYPE}" = "symlink" ]; then
        echo "Using build directory paths for symlink install"
        BOTA_DRIVER_NODE="${WORKSPACE_ROOT}/build/bota_driver/bota_driver_node"
        BOTA_DRIVER_LCNODE="${WORKSPACE_ROOT}/build/bota_driver/bota_driver_lcnode"
    else
        echo "Using install directory paths for regular build"
        BOTA_DRIVER_NODE="${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_node"
        BOTA_DRIVER_LCNODE="${WORKSPACE_ROOT}/install/bota_driver/lib/bota_driver/bota_driver_lcnode"
    fi
    
    # Remove capabilities from bota_driver_node
    if [ -f "${BOTA_DRIVER_NODE}" ]; then
        sudo setcap -r "${BOTA_DRIVER_NODE}" || true
        echo "Removed capabilities from bota_driver_node at: ${BOTA_DRIVER_NODE}"
    else
        echo "bota_driver_node not found at: ${BOTA_DRIVER_NODE}, skipping"
    fi
    
    # Remove capabilities from bota_driver_lcnode
    if [ -f "${BOTA_DRIVER_LCNODE}" ]; then
        sudo setcap -r "${BOTA_DRIVER_LCNODE}" || true
        echo "Removed capabilities from bota_driver_lcnode at: ${BOTA_DRIVER_LCNODE}"
    else
        echo "bota_driver_lcnode not found at: ${BOTA_DRIVER_LCNODE}, skipping"
    fi
else
    echo "No bota_driver binaries found in workspace, skipping workspace capability removal"
fi

echo

# --- Always try to remove capabilities from ros2_control_node ---
echo "Removing capabilities from ros2_control_node..."
ROS2_CONTROL_NODE="/opt/ros/${ROS_DISTRO}/lib/controller_manager/ros2_control_node"
if [ -f "${ROS2_CONTROL_NODE}" ]; then
    sudo setcap -r "${ROS2_CONTROL_NODE}" || true
    echo "Removed capabilities from ros2_control_node"
else
    echo "ros2_control_node not found at: ${ROS2_CONTROL_NODE}, skipping"
fi

echo
echo "=== EtherCAT Network Capabilities Removal Complete ==="


