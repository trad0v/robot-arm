# Robot arm

A tabletop arm with an STM32 motion controller and a ROS 2 Jazzy interface. The current simulator accepts a grip preset and a point in the arm base frame. The next milestone is to let a client select a tracked object by number and check whether the arm can reach and grasp it.

[Software architecture and repository map](architecture.md) · [Interactive diagrams](docs/architecture.html)

[![How the Linux companion and the STM32 divide a pick](docs/overview.svg)](architecture.md)

## See the wrist sensors

[Run Gazebo and RViz](gazebo/README.md) on Ubuntu 24.04 or Windows 11 with WSL 2. Replay the pick in Gazebo, view the wrist point cloud and RGB image in RViz, and rebuild the host simulation with GCC or FTLC.

[Open the Godot simulation](simulation/README.md) to replay the same pick and switch the RGB and 16 × 16 ToF channels independently. The optional ROS 2 bridge publishes images, intrinsics, point clouds and transforms under simulation-specific names. The controller still follows a coordinate goal.

## Run the host simulation

On Linux with GCC and GNU Make, run `make check-arm` from the repository root. This test uses simulated servos and needs no ROS installation. For the embedded builds and ROS acceptance suite, follow [the build instructions](PLAN.md#6-files-build-and-tests). The current server accepts `bolt`, `cup` or `generic` plus a base-frame point. It refuses new picks while the gripper senses a load. Place and release remain planned.

## Project map

| Area | Contents |
|---|---|
| [Firmware](arm) | Kinematics, pick sequence and gripper logic. The scheduler lives in core and board support in boards. |
| [ROS 2](ros_ws/src/arm_msgs) | `Pick.action` for the current server, plus `CanPick.srv` and `PickObject.action` for the planned companion. |
| [Design](docs/design.md) | Proposed /arm/can_pick and /arm/pick_object interfaces, calibration and validation tests. |
| [Mechanical](mechanical) | SolidCraft design and STEP sensor cover assembly. |
| [Electronics](electronics) | Wrist board constraints and open hardware decisions. |

## Hardware status

The controller uses example link lengths and simulated sensors. Before hardware operation, implement real drivers, joint and workspace limits, grip regulation, calibrated load detection and an independent emergency stop. The CAD has a wrist-roll axis that the four-axis simulator omits.
