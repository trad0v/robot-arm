# Source this file in every interactive terminal for the local Gazebo bench.
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo 'Missing /opt/ros/jazzy/setup.bash. Run bash install.sh first.' >&2
  return 1
fi
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=46 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_PARTITION=arm_local_bench
