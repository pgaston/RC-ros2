#!/bin/bash
# Fetches Point-LIO (a ROS 2 port with Unitree L1/L2 support), the L2's
# lidar-inertial odometry for now (#56), at the commit pinned in workspace.repos
# into src/point_lio_ros2. Safe to run again; stops rather than touch local changes.
#
# Then rebuild the image (./start_workspace.sh; it adds pcl_ros), and in the container:
#   colcon build --packages-up-to point_lio rc_hardware_control --symlink-install
#   ros2 launch rc_hardware_control sensors.launch.py lio:=true
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
read -r url version < <(awk '/^  [^ ]/{on=($1=="point_lio_ros2:")} on&&$1=="url:"{u=$2} on&&$1=="version:"{v=$2} END{print u, v}' workspace.repos)
[ -n "$url" ] && [ -n "$version" ] || { echo "point_lio_ros2 is not in workspace.repos." >&2; exit 1; }
[ -d src/point_lio_ros2/.git ] || git clone "$url" src/point_lio_ros2
cd src/point_lio_ros2
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
    echo "src/point_lio_ros2 has local changes; not touching it." >&2
    exit 1
fi
git cat-file -e "$version^{commit}" 2>/dev/null || git fetch origin
git checkout -q --detach "$version"
echo "src/point_lio_ros2 is at $version."
