# Robot arm architecture

The firmware accepts a point in the arm base frame and executes a pick locally. The planned Linux companion will let a ROS 2 client select a tracked object by number. **Today, `/arm/pick` is the only implemented action.** The supplied builds drive simulated servos.

[Repository map](#repository-map) · [Current controller](#current-controller) · [Picking by ID](#picking-by-id) · [Hardware integration](#hardware-integration) · [Verification](#verification)

## Repository map

Paths are relative to the repository root. Each row lists the files directly in that directory. The intermediate directories `ros_ws/` and `ros_ws/src/` contain the ROS package hierarchy.

| Directory | Responsibility | Tracked files |
|---|---|---|
| [app/](app/) | Startup, task registration and reconnect loop | [main.c](app/main.c) |
| [arm/](arm/) | Kinematics, motion and grasp state machine | [arm.c](arm/arm.c), [arm.h](arm/arm.h) |
| [core/](core/) | Interrupt scheduling and typed topics | [rt.c](core/rt.c), [rt.h](core/rt.h) |
| [boards/](boards/) | Board interface, startup and common linker sections | [board.h](boards/board.h), [sections.ld](boards/sections.ld), [semihosting.h](boards/semihosting.h), [startup.h](boards/startup.h) |
| [boards/mps2/](boards/mps2/) | QEMU targets and memory budgets | [board.c](boards/mps2/board.c), [f103c8.ld](boards/mps2/f103c8.ld), [f103cb.ld](boards/mps2/f103cb.ld), [h503.ld](boards/mps2/h503.ld) |
| [boards/pc/](boards/pc/) | Linux host port | [board.c](boards/pc/board.c) |
| [boards/stm32f405/](boards/stm32f405/) | F405 board support and memory map | [board.c](boards/stm32f405/board.c), [f405.ld](boards/stm32f405/f405.ld) |
| [port/](port/) | Zenoh clock, memory pool, serial framing and configuration | [make_config.py](port/make_config.py), [port.c](port/port.c), [port.h](port/port.h), [zenoh_generic_platform.h](port/zenoh_generic_platform.h) |
| [ros/](ros/) | Embedded ROS 2 action server and serialization | [pick_action.c](ros/pick_action.c), [pick_action.h](ros/pick_action.h) |
| [ros_ws/src/arm_msgs/](ros_ws/src/arm_msgs/) | ROS 2 package metadata and interface generation | [CMakeLists.txt](ros_ws/src/arm_msgs/CMakeLists.txt), [package.xml](ros_ws/src/arm_msgs/package.xml) |
| [ros_ws/src/arm_msgs/action/](ros_ws/src/arm_msgs/action/) | Compiled action contract | [Pick.action](ros_ws/src/arm_msgs/action/Pick.action) |
| [docs/](docs/) | Companion design and draft interfaces | [CanPick.srv](docs/CanPick.srv), [PickObject.action](docs/PickObject.action), [design.md](docs/design.md) |
| [mechanical/](mechanical/) | Original arm, sensor variant, cover assembly and preview | [robot-arm-sensor.sc](mechanical/robot-arm-sensor.sc), [robot-arm.sc](mechanical/robot-arm.sc), [sensor-cover.png](mechanical/sensor-cover.png), [sensor-cover.step](mechanical/sensor-cover.step) |
| [electronics/](electronics/) | Wrist PCB requirements and open decisions | [README.md](electronics/README.md) |
| [test/](test/) | Servo simulation, unit tests, timing, link and ROS acceptance tests | [acceptance.py](test/acceptance.py), [arm_test.c](test/arm_test.c), [cable.py](test/cable.py), [fasttick.c](test/fasttick.c), [frame_test.c](test/frame_test.c), [rig.py](test/rig.py), [sim.c](test/sim.c), [speed.c](test/speed.c), [stress.c](test/stress.c) |
| [third_party/](third_party/) | Dependency retrieval, patches and Bazel integration | [BUILD.bazel](third_party/BUILD.bazel), [changes.patch](third_party/changes.patch), [fetch.sh](third_party/fetch.sh), [pico_ros.BUILD](third_party/pico_ros.BUILD) |
| [platforms/](platforms/) | Bazel CPU targets and toolchains | [BUILD.bazel](platforms/BUILD.bazel) |
| [tools/](tools/) | Export baseline plan with embedded sources | [export_plan.py](tools/export_plan.py) |
| [Root](./) | Project overview, design baseline, contributor instructions and builds | [.bazelrc](.bazelrc), [.bazelversion](.bazelversion), [.gitignore](.gitignore), [AGENTS.md](AGENTS.md), [BUILD.bazel](BUILD.bazel), [MODULE.bazel](MODULE.bazel), [Makefile](Makefile), [PLAN.md](PLAN.md), [README.md](README.md), [architecture.md](architecture.md) |

Local outputs include `build/`, `bazel-*`, `ros_ws/{build,install,log}/`, the fetched `third_party/pico-ros/` checkout and generated `port/zenoh_generic_config.h`. The exporter uses an explicit file list. It packages the firmware baseline, so retain the repository for the CAD and companion design.

## Current controller

```mermaid
flowchart TD
    Client["ROS 2 Jazzy client"] <-->|"/arm/pick"| Router["rmw_zenohd on host"]
    Router <-->|"Serial · 921600 baud"| Bridge["Pico-ROS action server"]
    Bridge -->|"pick_cmd and pick_cancel"| Pick["pick_task · 100 Hz"]
    Pick -->|"pick_status"| Bridge
    Pick -->|"joint_target"| Servo["servo_task · 1 kHz"]
    Servo -->|"joint_state"| Pick
    Servo <-->|"board_servo_read and board_servo_write"| Sim["Simulated joints and gripper"]
```

### Follow a pick through the code

With the router and emulated arm running as described in [PLAN.md](PLAN.md#5-what-ros-2-sees), send the simulator's known target.

```bash
ros2 action send_goal --feedback /arm/pick arm_msgs/action/Pick \
  '{object: bolt, position: {x: 0.25, y: 0.05, z: 0.02}}'
```

1. **Accept.** In [pick_action.c](ros/pick_action.c), `on_send_goal()` decodes the ROS UUID, preset and point. It rejects concurrent goals. In [arm.c](arm/arm.c), `pick_plan()` checks inverse kinematics at the target and 80 mm above it. Coordinates are metres in the arm base frame. The string selects opening and force thresholds. An unknown string such as `"32"` selects the generic preset.
2. **Move.** The bridge associates the UUID with a local job number. Every 10 ms, `pick_task()` advances through approach, descent, grip and lift. It checks intermediate points as it moves. A reachable endpoint alone cannot guarantee a valid path.
3. **Actuate.** Every millisecond, `servo_task()` reads joint feedback, limits changes in the commanded joint angles and jaw opening, and writes the next setpoint. [sim.c](test/sim.c) supplies both board callbacks.
4. **Report.** The background loop sends feedback when the phase changes. The client receives a terminal ROS status, a success flag and a message. Empty grip, slip, unreachable path and phase timeout can abort execution.

### Timing and ownership

[main.c](app/main.c) binds the tasks to interrupt lines 20 and 21. On Cortex-M, SysTick and serial receive run at priorities 0 and 1, ahead of servo and pick at 2 and 3. Lower numbers run first. The PC build substitutes a host scheduler.

| Single writer | Internal topic | Consumer |
|---|---|---|
| Action server | `pick_cmd`, `pick_cancel` | Pick task |
| Pick task | `joint_target` | Servo task |
| Servo task | `joint_state` | Pick task |
| Pick task | `pick_status` | Action server and logger |

These are latest-value copies inside the controller. They do not queue every sample. Keep blocking I/O, logging, allocations and serialization outside the periodic tasks. The ROS link uses a fixed memory pool. Keep ROS and Zenoh dependencies out of `core/` and `arm/`.

### Cancellation and reconnect

- Cancel requests stop joint motion at the measured pose. During grip or lift, the current implementation continues commanding closure. Cancellation cannot replace an independent emergency stop.
- A disconnected controller continues its accepted pick. Once reconnected, query the original UUID **before sending another goal**. The bridge retains only the latest goal and a reset loses that record.
- After a reset or an unknown result, reconcile the physical grip before retrying. A new pick currently starts by opening the jaws and can drop a held object.

## Picking by ID

The proposed companion owns perception and selection. The STM32 retains local motion control. The following diagram describes the target design.

```mermaid
sequenceDiagram
    participant C as ROS client
    participant L as Linux companion
    participant W as Wrist sensors
    participant M as STM32
    C->>L: Scan workspace
    W-->>L: Images and depth
    L-->>C: Objects with IDs and feasibility
    C->>L: CanPick(32)
    L-->>C: Valid, reachable, graspable, reason
    C->>L: PickObject(32)
    L->>W: Reobserve target
    W-->>L: Updated geometry
    alt Same track and feasible path
        L->>M: Pick at base-frame point with grip preset
        M-->>L: Phase feedback and final result
        L-->>C: Outcome and holding state
    else Lost, ambiguous or blocked
        L-->>C: Explain failure without closing jaws
    end
```

| Planned interface | Responsibility |
|---|---|
| `/arm/scan` and `/arm/objects` | Observe the workspace and publish timestamped tracks in `arm_base`. |
| [`/arm/can_pick`](docs/CanPick.srv) | Read the latest assessment without motion. Check `valid` first. |
| [`/arm/pick_object`](docs/PickObject.action) | Revalidate the ID, select a grasp, execute and verify retention. |
| `/arm/place` | Move to a support point and verify release. |

**Reachable** means the joints can attain the grasp point. **Graspable** additionally requires compatible jaw width and orientation, clearance for both fingers, and a valid approach and lift. A stale or ambiguous track cannot authorize motion. Never transfer a lost ID to another object.

The drafts in `docs/` are outside the ROS build. Register future public interfaces in [arm_msgs](ros_ws/src/arm_msgs/CMakeLists.txt) and implement their servers on the companion. Keep the companion as the sole client of the coordinate executor during integration. Changing the embedded action also requires updating its hand-written serialization, hashes and buffer checks.

## Hardware integration

| Interface | Simulator | Hardware work |
|---|---|---|
| Geometry | 200 and 180 mm links, downward tool | CAD uses 135 and 130 mm links. Measure tool offsets, table plane, joint limits and encoder zeros. |
| Wrist | Four controlled axes | The CAD includes roll. Constrain it at calibrated zero for four-axis control or extend the kinematics. |
| Vision | One fixed simulated target | Calibrate RGB and depth relative to the hand. Transform observations at capture time and check visibility near the jaws. |
| Grip | Force threshold triggers lift | Regulate force, verify retention and block picks while loaded. |
| Safety | Kinematic bounds and timeouts | Validate swept volume, table clearance, startup, watchdog and independent stop before powered trials. |

See [the integration plan](docs/design.md) for mounting dimensions and test scenarios. The [sensor cover](mechanical/sensor-cover.step) uses provisional component envelopes.

## Verification

| Scope | Entry point | Evidence |
|---|---|---|
| Host logic | `make check-arm` | Kinematics, simulated picks, cancellation, slip, jams and randomized paths |
| Embedded and host builds | `make fetch` once, then `make -j4` and `make -j4 -O check` | Build targets, framing, topic stress, type checks and timing |
| ROS integration | Build and source the Jazzy workspace, then `make -j4 -O acceptance` | Goal handling, feedback, cancellation, reconnect and reset |
| Planned perception | [First integration test](docs/design.md#first-integration-test) | Distinguish unreachable, oversized and lost targets before grasping |

Full prerequisites and build commands are in [PLAN.md](PLAN.md#6-files-build-and-tests).
