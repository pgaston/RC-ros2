#!/bin/bash
# start_desktop.sh - start_workspace.sh for an x86_64 PC: the same workspace and
# launcher (isaac_ros_common's run_dev.sh, which picks its base image by uname),
# without the Jetson host setup, its devices or its packages. For analysing bags;
# see analysis/README.md. Run it again in another terminal to join the container.
#
#   RCCAR_DATA=/big/disk/bags ./start_desktop.sh    # default ~/rccar-bags
set -euo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"

fail() { echo "ERROR: $1" >&2; shift; printf '  %s\n' "$@" >&2; exit 1; }

[ "$(uname -m)" = x86_64 ] || fail "this is $(uname -m); on the car use ./start_workspace.sh"
[ "$(id -u)" -ne 0 ] || fail "run this as yourself, not root"
command -v docker >/dev/null || fail "Docker is not installed" "https://docs.docker.com/engine/install/ubuntu/"
docker ps >/dev/null 2>&1 || fail "you cannot run docker" "sudo usermod -aG docker $USER, then log out and in"
git lfs version >/dev/null 2>&1 || fail "git-lfs is not installed" "sudo apt install git-lfs && git lfs install && git lfs pull"
command -v envsubst >/dev/null || fail "envsubst is missing, which run_dev.sh uses" "sudo apt install gettext-base"
nvidia-smi >/dev/null 2>&1 || fail "no working NVIDIA driver, which NVIDIA's image needs" "Ubuntu: sudo ubuntu-drivers install; Pop!_OS: sudo apt install system76-driver-nvidia; then reboot"
docker info --format '{{json .Runtimes}}' | grep -q '"nvidia"' || fail "Docker has no NVIDIA runtime" \
    "https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html" \
    "then: sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker"

export ISAAC_ROS_WS="$PWD" RCCAR_DATA="${RCCAR_DATA:-$HOME/rccar-bags}"

# isaac_ros_common, as workspace.repos has it
if [ ! -x src/isaac_ros_common/scripts/run_dev.sh ]; then
    read -r url version < <(awk '/^  [^ ]/{on=($1=="isaac_ros_common:")} on&&$1=="url:"{u=$2} on&&$1=="version:"{v=$2} END{print u, v}' workspace.repos)
    git clone --depth 1 -b "$version" "$url" src/isaac_ros_common
fi
scripts/fetch_point_lio.sh

# Made here, or docker would make them as root. run_dev.sh mounts .Xauthority too.
mkdir -p runs "$RCCAR_DATA" ~/.ssh ~/.cache/huggingface
for file in ~/.gitconfig ~/.Xauthority; do
    # Docker makes a missing mount as a directory owned by root: an earlier container may have.
    if [ -d "$file" ]; then fail "$file is a directory, not a file" "sudo rmdir $file"; fi
    [ -e "$file" ] || touch "$file"
    [ -r "$file" ] || fail "you cannot read $file" "sudo chown $USER: $file"
done

# run_dev.sh reads these from the home directory, as in start_workspace.sh. The
# arguments file has a name of its own, so a car's setup is never replaced.
for name in .isaac_ros_common-config .isaac_ros_dev-dockerargs.desktop; do
    if [ "$(readlink -f ~/"$name" 2>/dev/null)" != "$PWD/docker/$name" ]; then
        if [ -e ~/"$name" ] || [ -L ~/"$name" ]; then mv --backup=numbered ~/"$name" ~/"$name.bak"; fi
        ln -s "$PWD/docker/$name" ~/"$name"
        echo "Linked ~/$name"
    fi
done
export DOCKER_ARGS_FILE=.isaac_ros_dev-dockerargs.desktop

cd src/isaac_ros_common/scripts
exec ./run_dev.sh -d "$ISAAC_ROS_WS" -i ros2_humble.desktop \
    -a "-v $ISAAC_ROS_WS/docker/setup_bashrc.user.sh:/usr/local/bin/scripts/entrypoint_additions/setup_bashrc.user.sh"
