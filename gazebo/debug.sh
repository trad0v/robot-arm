#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
source ./env.bash
root="${1:-$PWD/..}"
if [[ ! -r "$root/simulation/sample.c" ]]; then
  echo "Pass your robot-arm checkout, for example bash debug.sh ~/src/robot-arm"; exit 2
fi
root="$(cd "$root" && pwd)"
(cd "$root/ros_ws" && colcon build --packages-select arm_msgs --cmake-args -DCMAKE_BUILD_TYPE=Debug)
source "$root/ros_ws/install/local_setup.bash"
ros2 interface show arm_msgs/action/Pick
cc -std=c11 -Wall -Wextra -O0 -g3 -fno-omit-frame-pointer -I"$root/arm" -I"$root/core" \
    "$root/simulation/sample.c" "$root/arm/arm.c" "$root/test/sim.c" -lm -o ./arm-debug
./arm-debug > local-pick.txt
/usr/bin/python3 replay.py --check --trace local-pick.txt
gdb -q -ex 'break pick_task' -ex run ./arm-debug
