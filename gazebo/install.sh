#!/usr/bin/env bash
# Native Jazzy + Harmonic from the signed ROS 2 Ubuntu repository.
set -eo pipefail
cd -- "$(dirname -- "$0")"
source /etc/os-release
if [[ "$ID" != ubuntu || "${VERSION_ID:-}" != "24.04" ]]; then
    echo "Stopped before installing. This installer needs Ubuntu 24.04 (Noble). Found $PRETTY_NAME." >&2
    exit 2
fi
case "$(uname -m)" in
  x86_64|aarch64) ;;
  *) echo "Expected amd64 or arm64 Ubuntu."; exit 2 ;;
esac
if [[ "${1:-}" == --check ]]; then echo "Ubuntu 24.04 detected"; exit 0; fi
if [[ -n "${CONDA_PREFIX:-}${VIRTUAL_ENV:-}" || ( -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ) ]]; then
    echo "Open a clean terminal without conda, virtualenv or another ROS distribution."; exit 2
fi
export LC_ALL=C.UTF-8
echo "Installing ROS 2 Jazzy Desktop, Gazebo Harmonic, ROS bridges, GDB and build tools."
echo "This enables Ubuntu Universe and the official ROS 2 apt repository."
sudo apt-get update
sudo apt-get install --no-remove -y ca-certificates curl software-properties-common
sudo add-apt-repository -y universe
if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
    tmp=$(mktemp -d)
    trap 'rm -f "$tmp/source.deb"; rmdir "$tmp"' EXIT
    base=https://github.com/ros-infrastructure/ros-apt-source/releases
    release=$(curl --proto '=https' --proto-redir '=https' -fsSL -o /dev/null -w '%{url_effective}' "$base/latest")
    tag=${release##*/}
    [[ "$tag" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "Unexpected ROS apt source release tag"; exit 1; }
    curl --proto '=https' --proto-redir '=https' -fLsS --retry 3 "$base/download/$tag/ros2-apt-source_${tag}.noble_all.deb" -o "$tmp/source.deb"
    test "$(dpkg-deb -f "$tmp/source.deb" Package)" = ros2-apt-source
    sudo dpkg -i "$tmp/source.deb"
fi
sudo apt-get update
sudo apt-get install -y --no-remove ros-jazzy-desktop ros-jazzy-rqt-image-view ros-jazzy-ros-gz ros-jazzy-rmw-zenoh-cpp \
    ros-dev-tools gdb git build-essential python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix ros_gz_bridge
gz sim --versions
gz sdf -k arm.sdf
echo 'Ready. Run bash start.sh from this folder.'
