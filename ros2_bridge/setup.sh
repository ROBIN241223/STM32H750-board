#!/bin/bash
# Setup script for STM32 ROS2 Bridge on Raspberry Pi
# Run this on your Raspberry Pi 4/5

echo "=== STM32 ROS2 Bridge Setup ==="
echo ""

# Check ROS2
if ! command -v ros2 &> /dev/null; then
    echo "ERROR: ROS2 not found. Install the ROS 2 distribution supported by your Pi OS first."
    exit 1
fi
echo "ROS2 found: $(ros2 --version 2>&1)"

# Install serial and MAVLink dependencies
echo ""
echo "Installing pyserial and pymavlink..."
python3 -m pip install --user pyserial pymavlink

# Setup workspace
echo ""
echo "Setting up workspace..."
WORKSPACE=~/stm32_ws
mkdir -p $WORKSPACE/src
cp -r "$(dirname "$0")" $WORKSPACE/src/stm32_bridge

# Build
echo ""
echo "Building..."
source /opt/ros/humble/setup.bash
cd $WORKSPACE
colcon build --packages-select stm32_bridge
echo ""
echo "Source the workspace:"
echo "  source install/setup.bash"
echo ""
echo "Run the bridge:"
echo "  ros2 launch stm32_bridge bridge.launch.py serial_port:=/dev/ttyUSB0 mavlink_udp_port:=14550"
echo ""
echo "=== Setup Complete ==="
