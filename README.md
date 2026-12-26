# Robot arm

A tabletop arm with an STM32 motion controller and a ROS 2 Jazzy interface. The current simulator accepts a grip preset and a point in the arm base frame. The next milestone is to let a client select a tracked object by number and check whether the arm can reach and grasp it.

[Architecture and complete repository map](architecture.md)

## Run the host simulation

On Linux with GCC and GNU Make, run `make check-arm` from the repository root. This test uses simulated servos and needs no ROS installation. For the embedded builds and ROS acceptance suite, follow [the build instructions](PLAN.md#6-files-build-and-tests). The source files are already unpacked here.

## Project map

| Area | Contents |
|---|---|
| [Firmware](arm) | Kinematics, pick sequence and gripper logic. The scheduler lives in core and board support in boards. |
| [ROS 2](ros_ws/src/arm_msgs) | Pick.action for the current /arm/pick server. |
| [Design](docs/design.md) | Proposed /arm/can_pick and /arm/pick_object interfaces, calibration and validation tests. |
| [Mechanical](mechanical) | SolidCraft design and STEP sensor cover assembly. |
| [Electronics](electronics) | Wrist board constraints and open hardware decisions. |

## Hardware status

The controller uses example link lengths and simulated sensors. Before hardware operation, implement real drivers, joint and workspace limits, grip regulation, loaded-gripper interlocks and an independent emergency stop. The CAD has a wrist-roll axis that the four-axis simulator omits.
