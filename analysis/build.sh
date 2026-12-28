#!/bin/bash
# Builds what the analysis uses of the car's workspace, in the desktop container:
# the car's packages (URDF, IMU leveling, launch parameters) and Point-LIO.
set -e
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to rc_hardware_control point_lio \
    --packages-ignore isaac_ros_common isaac_common isaac_common_py \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
echo "Built. Open a new shell, or: source install/setup.bash"
