# Robot arm software architecture

[Interactive diagrams](docs/architecture.html) · [Repository map](#repository-map) · [Build and test](PLAN.md#6-files-build-and-tests)

Download the raw HTML and open it locally. Select objects **31–34**, step through a lift, or compare the two timeout traces. The guide works offline.

![Wrist sensing and grasp selection on Linux feed the coordinate action on the STM32. The lower row shows the implemented control loop.](docs/overview.svg)

## Simulated wrist sensing

[Godot scene and channel setup](simulation/README.md) · [ROS 2 bridge](simulation/bridge.py)

The virtual wrist streams RGB and ToF from the same pose. The bridge sends simulated data to ROS. Perception does not yet select or correct a grasp.

## Picking object 32

| Request | Response | Status |
|---|---|---|
| [`/arm/can_pick`](ros_ws/src/arm_msgs/srv/CanPick.srv) with `object_id: 32` | Valid track, reachability, grasp feasibility and reason. No motion. | Contract only |
| [`/arm/pick_object`](ros_ws/src/arm_msgs/action/PickObject.action) with `object_id: 32` | Feedback, result code and held ID. Recheck the same track before motion. | Contract only |
| [`/arm/pick`](ros_ws/src/arm_msgs/action/Pick.action) with a preset and XYZ | Phase, progress, success and message | Server with simulated servos |

```mermaid
flowchart TD
    I["PickObject(32)"] --> V{"Same track, fresh pose?"}
    V -->|No| X["Stop and report why"]
    V -->|Yes| R{"Within joint limits?"}
    R -->|No| X
    R -->|Yes| G{"Jaws fit and route clear?"}
    G -->|No| X
    G -->|Yes| P["Send preset and XYZ"]
    P --> C{"Controller ready and goal valid?"}
    C -->|No| X
    C -->|Yes| M["Approach, descend, grip, lift"]
```

The companion must distinguish **reachable** from **graspable**. With four axes, a reachable point can still require a jaw orientation the wrist cannot achieve. [Wrist calibration and observation plan](docs/design.md#observation-and-grasp)

## Controller data flow

```mermaid
flowchart TD
    Client["ROS 2 client"] <-->|"/arm/pick"| Router["rmw_zenohd"]
    Router <-->|"Serial · 921600 baud"| Bridge["Pico-ROS action server"]
    Bridge -->|"pick_cmd and pick_cancel"| Pick["pick_task · 100 Hz"]
    Pick -->|"pick_status"| Bridge
    Pick -->|"joint_target · TRACK or HOLD"| Servo["servo_task · 1 kHz"]
    Servo -->|"joint_state, joint_command and grip_fault"| Pick
    Servo -->|"joint_state at admission"| Bridge
    Servo <-->|"Read and write"| Sim["Simulated joints and gripper"]
```

[Startup](app/main.c) registers both tasks. [Internal topics](core/rt.h) carry the latest sample from a single writer. [The bridge](ros/pick_action.c) handles ROS traffic outside the [periodic control loops](arm/arm.c).

<details>
<summary>Try the coordinate action in simulation</summary>

With the [test rig running](PLAN.md#6-files-build-and-tests), send the fixture point in metres relative to `arm_base`.

```bash
ros2 action send_goal --feedback /arm/pick arm_msgs/action/Pick \
  '{object: bolt, position: {x: 0.25, y: 0.05, z: 0.02}}'
```

The preset must be `bolt`, `cup` or `generic`. Only the companion will resolve numeric IDs. A successful lift leaves the hand loaded. The simulator has no place action yet.

</details>

## Design review

![After a simulated descent jam clears, the old command moves the tip down 22.48 mm. The new measured hold produces zero travel in that test.](docs/timeout.svg)

| Finding | Change or remaining work |
|---|---|
| A second pick could drop a held part | Check for an unloaded hand at admission and in the servo task until intentional closing begins. Latch contact or invalid force against the pick ID, stop motion and prevent further opening. |
| A point below the simulated table could pass inverse kinematics | Refuse negative Z. Swept-volume collision checking is still needed. |
| One missing joint sample became the command, and servo power came back to an old one | Send nothing while a joint is unknown and end the pick. Start again from the measured pose. The hardware driver must remember every loss of servo power, however short. |
| A failed encoder could send the arm to a wrong pose | Do not use an angle that the joint cannot have, and stand still. If that lasts, refuse goals until a reset. After an emergency stop the arm may be anywhere, so there a wrong angle goes unnoticed: find the broken encoder first. |
| Turning a tilted tool upright on the spot could drive it into the table | Raise the arm to a fixed ready pose first. The shoulder goes up before the other joints, and comes down after the elbow. Do the same when the hand is too far out to rise from where it is. A tool that is only slightly tilted keeps its tilt until the hand is 1 cm higher. If the arm sinks instead, for example because a joint is slow, end the pick. |
| A straight path between two reachable points often ran through the base | Change radius, yaw and height in proportion. The hand then swings around the base at crossing height, so keep that arc clear. |
| A timeout left an active drive target | On cancellation or fault, hold the next measured pose that can be trusted. A closed hand keeps its command. |
| Cable loss can leave the client unsure of the outcome | The controller continues locally. Query the same UUID after reconnecting. Only the latest accepted goal survives. A reset loses it. Reconcile the grip before retrying. |
| Simulator and CAD geometry differ | The simulator uses 200/180 mm links. CAD uses 135/130 mm and adds wrist roll. Calibrate the model and constrain roll for four-axis operation. |
| The simulated force keeps rising after lift begins | The preset selects a threshold. Hardware still requires grip regulation, calibrated load sensing, limits and an independent stop. |

<details>
<summary>Reproduce the host checks and plot data</summary>

```bash
make check-arm
gcc -std=gnu11 -O1 -Iarm -Icore test/trace.c arm/arm.c test/sim.c -lm -o /tmp/arm-trace
/tmp/arm-trace
/tmp/arm-trace jam
```

The first trace records a simulated bolt pick every 10 ms. The second blocks descent until timeout and logs 300 ms after unblocking. Subtract the first Z reading from each sample. For the old curve, compile the same [trace harness](test/trace.c) against the headers, controller and simulator from [a350434](https://github.com/trad0v/robot-arm/commit/a3504343887edb38ea67b0f857a6c58beffbdd6f). Physical braking has not been tested.

</details>

## Repository map

<details>
<summary>Show every tracked directory and file</summary>

Paths are relative to the repository root. Each row lists the files directly in that directory. The intermediate directories `ros_ws/` and `ros_ws/src/` contain the ROS package hierarchy.

| Directory | Responsibility | Tracked files |
|---|---|---|
| [.github/workflows/](.github/workflows/) | Checks on every pull request | [ci.yml](.github/workflows/ci.yml) |
| [app/](app/) | Startup, task registration and reconnect loop | [main.c](app/main.c) |
| [arm/](arm/) | Kinematics, motion and grasp state machine | [arm.c](arm/arm.c), [arm.h](arm/arm.h) |
| [core/](core/) | Interrupt scheduling and typed topics | [rt.c](core/rt.c), [rt.h](core/rt.h) |
| [boards/](boards/) | Board interface, startup and common linker sections | [board.h](boards/board.h), [sections.ld](boards/sections.ld), [semihosting.h](boards/semihosting.h), [startup.h](boards/startup.h) |
| [boards/mps2/](boards/mps2/) | QEMU targets and memory budgets | [board.c](boards/mps2/board.c), [f103c8.ld](boards/mps2/f103c8.ld), [f103cb.ld](boards/mps2/f103cb.ld), [h503.ld](boards/mps2/h503.ld) |
| [boards/pc/](boards/pc/) | Linux host port | [board.c](boards/pc/board.c) |
| [boards/stm32f405/](boards/stm32f405/) | F405 board support and memory map | [board.c](boards/stm32f405/board.c), [f405.ld](boards/stm32f405/f405.ld), [overrun.c](boards/stm32f405/overrun.c) |
| [port/](port/) | Zenoh clock, memory pool, serial framing and configuration | [make_config.py](port/make_config.py), [port.c](port/port.c), [port.h](port/port.h), [zenoh_generic_platform.h](port/zenoh_generic_platform.h) |
| [ros/](ros/) | Embedded ROS 2 action server and serialization | [pick_action.c](ros/pick_action.c), [pick_action.h](ros/pick_action.h) |
| [ros_ws/src/arm_msgs/](ros_ws/src/arm_msgs/) | ROS 2 package metadata and interface generation | [CMakeLists.txt](ros_ws/src/arm_msgs/CMakeLists.txt), [package.xml](ros_ws/src/arm_msgs/package.xml) |
| [ros_ws/src/arm_msgs/action/](ros_ws/src/arm_msgs/action/) | Controller and companion action contracts | [Pick.action](ros_ws/src/arm_msgs/action/Pick.action), [PickObject.action](ros_ws/src/arm_msgs/action/PickObject.action) |
| [ros_ws/src/arm_msgs/srv/](ros_ws/src/arm_msgs/srv/) | Read-only feasibility contract | [CanPick.srv](ros_ws/src/arm_msgs/srv/CanPick.srv) |
| [docs/](docs/) | Interactive guide, diagrams and integration plan | [architecture.html](docs/architecture.html), [design.md](docs/design.md), [overview.svg](docs/overview.svg), [timeout.svg](docs/timeout.svg) |
| [mechanical/](mechanical/) | Original arm, sensor variant, cover assembly and preview | [robot-arm-sensor.sc](mechanical/robot-arm-sensor.sc), [robot-arm.sc](mechanical/robot-arm.sc), [sensor-cover.png](mechanical/sensor-cover.png), [sensor-cover.step](mechanical/sensor-cover.step) |
| [electronics/](electronics/) | Wrist PCB requirements and open decisions | [README.md](electronics/README.md) |
| [gazebo/](gazebo/) | Gazebo world, wrist sensors in RViz and replay of a recorded pick | [.gitignore](gazebo/.gitignore), [README.md](gazebo/README.md), [Start-Windows.cmd](gazebo/Start-Windows.cmd), [arm-rviz.sh](gazebo/arm-rviz.sh), [arm.sdf](gazebo/arm.sdf), [check.py](gazebo/check.py), [compare.py](gazebo/compare.py), [debug.sh](gazebo/debug.sh), [env.bash](gazebo/env.bash), [fast.sh](gazebo/fast.sh), [install.sh](gazebo/install.sh), [pick.txt](gazebo/pick.txt), [pick_trace.py](gazebo/pick_trace.py), [replay.py](gazebo/replay.py), [replay.sh](gazebo/replay.sh), [setup.sh](gazebo/setup.sh), [start.sh](gazebo/start.sh), [test_lift.py](gazebo/test_lift.py), [test_replay.py](gazebo/test_replay.py) |
| [simulation/](simulation/) | Godot scene, virtual wrist sensors and ROS bridge | [.gitignore](simulation/.gitignore), [README.md](simulation/README.md), [arm.gd](simulation/arm.gd), [arm.tscn](simulation/arm.tscn), [bridge.py](simulation/bridge.py), [build.sh](simulation/build.sh), [model.cpp](simulation/model.cpp), [pack.gd](simulation/pack.gd), [project.godot](simulation/project.godot), [sample.c](simulation/sample.c), [sensors.gd](simulation/sensors.gd), [test_bridge.py](simulation/test_bridge.py) |
| [test/](test/) | Servo simulation, unit tests, timing, link and ROS acceptance tests | [acceptance.py](test/acceptance.py), [action_test.c](test/action_test.c), [arm_test.c](test/arm_test.c), [cable.py](test/cable.py), [fasttick.c](test/fasttick.c), [frame_test.c](test/frame_test.c), [rig.py](test/rig.py), [sim.c](test/sim.c), [speed.c](test/speed.c), [stress.c](test/stress.c), [trace.c](test/trace.c) |
| [third_party/](third_party/) | Dependency retrieval, patches and Bazel integration | [BUILD.bazel](third_party/BUILD.bazel), [changes.patch](third_party/changes.patch), [fetch.sh](third_party/fetch.sh), [pico_ros.BUILD](third_party/pico_ros.BUILD) |
| [platforms/](platforms/) | Bazel CPU targets and toolchains | [BUILD.bazel](platforms/BUILD.bazel) |
| [tools/](tools/) | Export baseline plan with embedded sources | [export_plan.py](tools/export_plan.py) |
| [Root](./) | Project overview, design baseline, contributor instructions and builds | [.bazelrc](.bazelrc), [.bazelversion](.bazelversion), [.gitattributes](.gitattributes), [.gitignore](.gitignore), [AGENTS.md](AGENTS.md), [BUILD.bazel](BUILD.bazel), [MODULE.bazel](MODULE.bazel), [Makefile](Makefile), [PLAN.md](PLAN.md), [README.md](README.md), [architecture.md](architecture.md) |

Local outputs include `build/`, `bazel-*`, `ros_ws/{build,install,log}/`, the fetched `third_party/pico-ros/` checkout and generated `port/zenoh_generic_config.h`. The exporter uses an explicit file list. It packages the firmware, its tests and `docs/design.md`, so retain the repository for the CAD, the simulators and the electronics.

</details>
