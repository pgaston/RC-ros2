#!/bin/bash
# Fetches Unitree's L2 lidar SDK and ROS 2 driver (unilidar_sdk2) at the commit
# pinned in workspace.repos into src/unilidar_sdk2, and leaves its ROS 1 package
# out of the build. Safe to run again; stops rather than touch local changes.
#
# Then rebuild the image (./start_workspace.sh; it adds PCL), and in the container:
#   colcon build --packages-up-to unitree_lidar_ros2 rc_hardware_control --symlink-install
#   ros2 launch rc_hardware_control l2_test.launch.py
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
read -r url version < <(awk '/^  [^ ]/{on=($1=="unilidar_sdk2:")} on&&$1=="url:"{u=$2} on&&$1=="version:"{v=$2} END{print u, v}' workspace.repos)
[ -n "$url" ] && [ -n "$version" ] || { echo "unilidar_sdk2 is not in workspace.repos." >&2; exit 1; }
[ -d src/unilidar_sdk2/.git ] || git clone "$url" src/unilidar_sdk2
cd src/unilidar_sdk2
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
    echo "src/unilidar_sdk2 has local changes; not touching it." >&2
    exit 1
fi
git cat-file -e "$version^{commit}" 2>/dev/null || git fetch origin
git checkout -q --detach "$version"
# The repo also holds a ROS 1 (catkin) package, which colcon would try to build.
touch unitree_lidar_ros/COLCON_IGNORE
echo "src/unilidar_sdk2 is at $version."
