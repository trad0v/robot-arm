#!/usr/bin/env bash
# Run in the same Ubuntu installation as the arm demo. No sudo required.
set -eo pipefail
camera=0
for option in "$@"; do
  case "$option" in
    --camera) camera=1 ;;
    --software) export LIBGL_ALWAYS_SOFTWARE=1 ;;
    *) echo 'Usage: bash arm-rviz.sh [--camera] [--software]'; exit 2 ;;
  esac
done
if [[ -r /opt/ros/jazzy/setup.bash ]]; then
  source /opt/ros/jazzy/setup.bash
elif [[ "${ROS_DISTRO:-}" != jazzy ]]; then
  echo 'Open the same Ubuntu distribution as Gazebo. ROS 2 Jazzy is missing here.' >&2
  exit 1
fi
export ROS_DOMAIN_ID=46 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if ! command -v rviz2 >/dev/null; then
  echo 'RViz is missing. In Ubuntu run sudo apt install ros-jazzy-rviz2' >&2
  exit 1
fi
work="$(mktemp -d)"
trap 'rm -f -- "$work/wrist.rviz"; rmdir -- "$work"' EXIT
python3 - "$work/wrist.rviz" "$camera" <<'PY'
import json, sys, time, math, struct
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

topic = '/arm/gz/lidar/points'
print(f'Listening for {topic} on ROS domain 46. Keep Gazebo playing.', flush=True)
rclpy.init(args=[])
node = rclpy.create_node('arm_rviz_frame_reader')
cloud = None
def receive(msg):
    global cloud
    if msg.header.frame_id.strip():
        cloud = msg
sub = node.create_subscription(PointCloud2, topic, receive, qos_profile_sensor_data)
try:
    end = time.monotonic() + 20
    while cloud is None and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if cloud is None:
        count = node.count_publishers(topic)
        print(f'Found {count} ROS publisher(s) but no cloud with a frame ID.')
        if count:
            sys.exit('Check Gazebo Play and rendering. Run python3 check.py after sourcing env.bash in the arm folder.')
        sys.exit('Start the arm demo with LiDAR enabled in the same WSL distribution. Check ROS domain 46.')
finally:
    node.destroy_node()
    rclpy.shutdown()
frame = cloud.header.frame_id.strip()
print(f'Cloud frame = {frame} | {cloud.width} x {cloud.height}', flush=True)
# Check points without assuming packed fields or unpadded rows.
fields = {f.name:f for f in cloud.fields}
if all(k in fields and fields[k].datatype == PointField.FLOAT32 for k in 'xyz'):
    unpack = struct.Struct(('>' if cloud.is_bigendian else '<') + 'f').unpack_from
    offsets = [fields[k].offset for k in 'xyz']
    valid = 0
    for row in range(cloud.height):
        for col in range(cloud.width):
            base = row * cloud.row_step + col * cloud.point_step
            if all(math.isfinite(unpack(cloud.data, base + d)[0]) for d in offsets):
                valid += 1
    print(f'{valid} finite XYZ returns in this frame.', flush=True)
    if not valid:
        print('No finite returns yet. RViz will keep listening as the wrist moves.', flush=True)
config = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Enabled: true
  Global Options:
    Background Color: 19; 25; 35
    Fixed Frame: """ + json.dumps(frame) + """
    Frame Rate: 30
  Displays:
    - Class: rviz_default_plugins/PointCloud2
      Name: Wrist LiDAR
      Enabled: true
      Value: true
      Topic:
        Value: /arm/gz/lidar/points
        Depth: 5
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Durability Policy: Volatile
      Position Transformer: XYZ
      Color Transformer: AxisColor
      Axis: X
      Use Fixed Frame: false
      Autocompute Value Bounds: false
      Min Value: 0
      Max Value: 0.6
      Style: Points
      Size (Pixels): 6
      Alpha: 1
      Decay Time: 0
    - Class: rviz_default_plugins/Axes
      Name: Sensor origin
      Enabled: true
      Value: true
      Reference Frame: <Fixed Frame>
      Length: 0.045
      Radius: 0.0015
"""
if sys.argv[2] == "1":
    config += """    - Class: rviz_default_plugins/Image
      Name: Wrist RGB
      Enabled: true
      Value: true
      Topic:
        Value: /arm/gz/camera/image_raw
        Depth: 3
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Durability Policy: Volatile
      Transport Hint: raw
"""
config += """  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/Measure
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Target Frame: <Fixed Frame>
      Focal Point:
        X: 0.16
        Y: 0
        Z: 0
      Distance: 0.65
      Pitch: 0.38
      Yaw: 3.65
      Near Clip Distance: 0.003
  Value: true
Window Geometry:
  Width: 820
  Height: 640
"""
Path(sys.argv[1]).write_text(config, encoding='utf-8')
PY
rviz2 -d "$work/wrist.rviz" --ros-args -p use_sim_time:=true
