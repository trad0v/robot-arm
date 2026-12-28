# Four-axis arm in Godot 4

Run the C controller against its virtual servos, then replay the measured joints and simulate two wrist sensors. Godot casts rays against the hand, both jaws, the test piece and the table. This is a kinematic replay. The C fixture determines contact and attachment. Sensor data does not drive the pick.

## Open the scene

Use Godot 4.8 and a C11/C++17 toolchain. From the repository root run the following on Linux.

```bash
cd simulation
sh build.sh
godot --headless --path . -- --capture
godot --path .
```

Drag to orbit, scroll to zoom and use the timeline to pause or step through the pick. Switch the RGB and LiDAR channels independently. Yellow means near, green means intermediate and blue means far. Black marks invalid cells. The carrier is illustrative.

Capture precomputes all 181 pairs and can take several minutes. To recompute each displayed sample on the CPU, use `godot --path . -- --live`. Playback can skip samples on a slow machine. After changing geometry, camera parameters or the controller, repeat the build and capture steps to refresh the cache. For a portable Godot pack run `godot --headless --path . --script pack.gd` after capture, then `godot --main-pack build/wrist.pck`.

## Stream to ROS 2

```mermaid
flowchart TD
    C["C controller + simulated servos"] --> G["Godot replay"]
    G --> R["Wrist RGB"]
    G --> D["16 × 16 ToF rays"]
    R --> B["Local bridge"]
    D --> B
    B --> I["Image + CameraInfo"]
    B --> P["Organized XYZ cloud"]
    B --> T["Optical frames in TF"]
```

With ROS 2 Jazzy, rclpy, tf2_ros and the standard message packages available, run `python3 bridge.py` from this directory in a sourced terminal. In Godot enable **Send to ROS 2 bridge** and play. For headless operation use `godot --headless --path . -- --stream`. Append `--no-camera` or `--no-lidar` to suppress a channel. Streaming is off by default. No motor commands are transmitted.

| Topic | Type | Data |
|---|---|---|
| `/arm/sim/camera/image_raw` | sensor_msgs/Image | 160 × 120 RGB8 |
| `/arm/sim/camera/camera_info` | sensor_msgs/CameraInfo | Pinhole intrinsics, horizontal FOV 82° |
| `/arm/sim/lidar/points` | sensor_msgs/PointCloud2 | 16 × 16 XYZ in metres, 68° field of view per axis |
| `/tf` | tf2_msgs/TFMessage | arm_base to sim_wrist_rgb_optical and sim_wrist_lidar_optical |

Use RViz with fixed frame `arm_base`, best-effort Image and PointCloud2 displays. The bridge timestamps each received pair and its transforms with one ROS clock reading. The replay can pause, seek and loop. Arrival time is independent of the recorded sample time. No simulation clock is published.

## Sensor assumptions

The optical centers are 23 mm outward from the tool centerline, ±5 mm across it, and 41 mm (RGB) and 48 mm (ToF) above the tip. Both look inward by 24° from vertical. These provisional offsets maintain the board concept's 10 mm lateral and 7 mm axial separation. The CAD has no tilt yet: there the board faces along the fingers. The simulator uses a vertical tool and 200/180 mm links. The physical CAD uses 135/130 mm links.

Each ToF zone samples the first surface along its center ray. Ranges outside 5–600 mm are invalid. These are synthetic settings with ideal geometry, no multipath, lens distortion or noise model. Finger returns are retained. A low reading alone cannot identify the object. No physical camera or LiDAR driver is included.

## Verification

Run `python3 -m unittest test_bridge` after capture. For a socket check without ROS, run `python3 bridge.py --check --frames 10` alongside the streaming scene. The bridge accepts one local TCP connection on port 9732. Each little-endian packet contains sample time in ms and enabled-channel mask as uint32, then two poses of seven float32 values (XYZ mm and quaternion XYZW). Bit 0 adds 57,600 RGB bytes and bit 1 adds 256 float32 radial distances in mm. Frames can be dropped under backpressure.
