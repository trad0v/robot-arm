#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source ./env.bash
export GZ_PARTITION=arm_local_bench
world="$PWD/arm.sdf"
args=('/arm/gz/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'
      '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
if [[ "${CAMERA:-1}" == 1 ]]; then
    args+=('/arm/gz/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
           '/arm/gz/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')
fi
if [[ "${LIDAR:-1}" == 1 ]]; then
    args+=('/arm/gz/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked')
fi
for joint in yaw shoulder elbow wrist left right; do
    args+=("/arm/gz/cmd/$joint@std_msgs/msg/Float64]gz.msgs.Double")
done
if [[ "${1:-}" == --software ]]; then export LIBGL_ALWAYS_SOFTWARE=1; fi
gz sdf -k "$world"
# Start the world and the bridge as separate processes. Close Gazebo to exit. The bridge waits until Gazebo runs:
# if both start together, it can happen that some of the joints never get a command.
bridge_bin="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
[[ -x "$bridge_bin" ]] || { echo "Install ros-jazzy-ros-gz-bridge"; exit 1; }
(until timeout 3 gz topic -e -n 1 -t /world/bench/dynamic_pose/info > /dev/null 2>&1; do :; done; exec "$bridge_bin" "${args[@]}") &
bridge=$!
cleanup() {
    if [[ -n "${sender:-}" ]]; then
        kill -TERM "$sender" 2>/dev/null || true
        wait "$sender" 2>/dev/null || true
    fi
    kill -TERM "$bridge" 2>/dev/null || true
    wait "$bridge" 2>/dev/null || true
}
trap cleanup EXIT
if [[ "${AUTOPLAY:-0}" == 1 ]]; then
    echo "Waiting for Gazebo before running one simulated pick."
    /usr/bin/python3 replay.py --autoplay --trace "${ARM_TRACE:-pick.txt}" &
    sender=$!
fi
gz sim -r "$world"
