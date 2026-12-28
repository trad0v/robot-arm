# Gazebo and RViz

Run the four-axis arm in Gazebo Harmonic and inspect the wrist sensors in RViz. This demo sends a trajectory from the host controller to six simulated joints. It needs no physical arm. Keep the simulator on its own ROS domain.

## Start the arm

Clone or download the **whole repository**. Use an Ubuntu 24.04 desktop or Windows 11 with Ubuntu 24.04 on WSL 2 and WSLg. In Ubuntu, open a terminal at the repository root and run the following commands.

```bash
cd gazebo
bash setup.sh
```

On Windows, you can instead open `gazebo/Start-Windows.cmd`. It looks for a distribution called `Ubuntu-24.04`. Choose **N** to replay the included trajectory or **Y** to compile the C controller with FTLC. If your Ubuntu 24.04 distribution has a different name, run the Ubuntu commands inside it.

The first launch uses sudo to enable Ubuntu Universe and the official ROS package source and to install ROS 2 Jazzy Desktop, Gazebo, ros_gz, RViz and development tools. Review [install.sh](install.sh) for package details. Use a normal account with an internet connection and no other ROS environment active.

After the bridge connects, one replay starts automatically. The orange arm grips a teal cylinder and lifts it by about 75 mm. Contact and slip depend on the simulated physics. Close Gazebo or the terminal to stop. For a blank window try `bash setup.sh --software`. For manual control use `bash setup.sh --no-replay` and start the replay with `bash replay.sh` in a second terminal.

## View the wrist sensors

Keep Gazebo playing. In a second terminal in the same Ubuntu installation, run these commands from the repository root.

```bash
cd gazebo
bash arm-rviz.sh --camera
```

For the point cloud alone, omit `--camera`. Add `--software` if RViz has rendering problems. Place the two windows side by side. The launcher reads the LiDAR frame ID from the first cloud, colors points along the sensor X axis and uses Best Effort reliability. The moving wrist is the reference frame. A base-frame transform tree is not provided.

| ROS 2 topic | Data |
|---|---|
| `/arm/gz/lidar/points` | 16 × 16 PointCloud2 at a target rate of 20 Hz |
| `/arm/gz/camera/image_raw` | 320 × 240 wrist RGB, with the jaws at the top |
| `/arm/gz/camera/camera_info` | Camera calibration |
| `/arm/gz/joint_states` | Four arm joints and two fingers. All read 0 at the start, where the controller's angles are 0.3, 1.4, -1.7 and -1.27 rad |
| `/clock` | Simulation time |

To check message delivery, run `source env.bash` followed by `python3 check.py` in the gazebo folder. Each new terminal needs that environment for ROS CLI commands. The launch scripts set domain 46 and local discovery. To disable one bridge use `CAMERA=0 bash setup.sh` or `LIDAR=0 bash setup.sh`. RViz needs the LiDAR bridge to detect its frame.

## Rebuild and debug

From this folder, choose the command for your task.

| Command | Result |
|---|---|
| `bash setup.sh --ftlc` | Rebuild the trajectory and open Gazebo |
| `bash fast.sh --gcc` | Generate local-pick.txt with GCC |
| `bash fast.sh --compare` | Compare GCC and FTLC builds and run the host tests |
| `bash fast.sh --debug` | Break at pick_task in GDB |
| `bash debug.sh` | Build the ROS interfaces and start the GCC host fixture in GDB |
| `bash replay.sh --trace local-pick.txt` | Bring the arm to its start and the part back to its place, then send the rebuilt trajectory to the running simulation |
| `source env.bash` and then `python3 test_lift.py` | Pick several times in a row without a window, also after a replay that was broken off, and check that the hand lifts the part and holds it. Takes about two minutes |

[fast.sh](fast.sh) downloads optional [FTLC 0.4.25](https://github.com/rysana-os/ftlc/releases/tag/0.4.25) into the user cache and checks its pinned SHA-256. It compiles only the host C simulation and tests. ROS and STM32 builds keep their normal compilers. The comparison checks the deterministic pick trace and named tests. Random test totals can vary by C runtime.

## Scope

[arm.sdf](arm.sdf) uses 200 and 180 mm links with estimated mass and friction. The controller samples come from [sample.c](../simulation/sample.c) with simulated servos. The bridge sends position targets to `/arm/gz/cmd/{yaw,shoulder,elbow,wrist,left,right}`. Gazebo contact and sensor readings do not feed back into the controller. This demo does not start a ROS pick action server. Do not remap its commands to hardware.
