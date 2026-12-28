# Build plan: a robot arm controller in C that takes "pick X from (x, y, z)" from ROS 2

The arm gets one command over ROS 2, such as "pick the bolt at (0.25, 0.05, 0.02)", and does the rest itself: motion, grip, checks, and safe behaviour when the cable comes out. It works like an octopus: a central computer gives the task, and the arm has its own know-how.

**Validation status.** For every pull request, GitHub runs all checks of section 6: on the PC, on four emulated boards and against ROS 2 Jazzy. The servos are simulated. No physical arm has been validated.

The simulator accepts only `bolt`, `cup` and `generic`. A successful grasp blocks further picks while a load is sensed. The test rig starts a fresh simulated scene between independent successful picks. No physical release command exists yet.

## 1. How to use this plan

Give it to any AI model or engineer. There are two forms: the project folder, and one Markdown file that has this plan followed by the firmware, its tests and `docs/design.md`, but not the simulators and the CAD. To unpack the single file into an empty folder, run this there:

```bash
python3 -c "
import os, re, sys
plan, files = open(sys.argv[1], encoding='utf-8').read().split('\n\n# Appendix: all source files\n')
open('PLAN.md', 'w', encoding='utf-8').write(plan + '\n')
for path, text in re.findall(r'^### \x60([^\x60\n]+)\x60\n\n\x60{4}\w*\n(.*?)^\x60{4}$', files, re.S | re.M):
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    open(path, 'w', encoding='utf-8').write(text)
" /path/to/arm-os-plan.md
```

A prompt to give with it:

> Here is a build plan with its source code. Set the project up and make the tests of section 6 pass before you change anything. Then do milestone M1 (or the one I name). Follow the rules in section 1. If a test that passed before now fails, stop and fix that first. Tell me plainly what you could not test.

**Rules for whoever builds this**

1. `core/` and `arm/` never include anything from ROS or Zenoh. Both builds enforce it.
2. Every topic has one writer. Publish with a pointer; the topic copies the message. Never store a pointer you were given.
3. Tasks never wait. No delays, printing, memory allocation or link access in a task. Anything slow belongs in the background loop.
4. Only the ROS link allocates memory, and only from its own fixed pool.
5. New behaviour comes with a test: what the arm does in `test/arm_test.c` (about ten seconds), what ROS sees in `test/acceptance.py` (real ROS 2).
6. After every change run `make -j4`, `make -j4 -O check` and `make -j4 -O acceptance`.
7. Do not tidy away the odd-looking lines listed in section 8. Each one is there for a reason that is easy to miss.

## 2. Decisions and reasons

| Question | Choice | Reason |
|---|---|---|
| Language | C11 | Few language features are needed, and the chip code and the Zenoh library are C anyway. The main thing C++ would have added is catching a wrong message type. The typed topics below do that in C: a wrong type is a compile error. |
| Operating system | None. About 110 lines of C replace FreeRTOS | The chip's interrupt controller already is a priority scheduler. A task is an interrupt that runs to completion, so there are no context switches, no locks, and only one stack to size. It costs 300 bytes of flash and 12 bytes of RAM. |
| Messages between tasks | Typed topics that keep the newest value | Passing a pointer to the sender's stack looks cheaper, but the memory is reused as soon as the sender returns. Under stress, 46,145 of 60,000 reads were corrupted that way, and 0 with a topic. A topic costs 17 instructions to publish and 13 to 23 to read. |
| Link to ROS 2 | Zenoh (Pico-ROS with zenoh-pico), not DDS | ROS 2 has an official Zenoh middleware, `rmw_zenoh`. The arm appears as a normal ROS 2 node, and the PC needs only the router that `rmw_zenoh` uses anyway. |
| Type of the pick command | A ROS 2 action | A pick takes seconds, can fail, reports progress, and must be cancellable. A topic gives no answer, and a service has no progress and no cancel. |
| Where the picking logic runs | On the arm | Only about one command per second crosses the link, so its delay hardly matters, and the arm can finish a pick with the cable unplugged. |
| If the link drops in mid-pick | The arm finishes the pick | Decided by the arm's owner. The arm has everything it needs for the pick, and ROS can fetch the result once the link is back. |
| Chip | STM32H5 or F4 for the arm | An F103 runs it too, even the small F103C8 (64 KB flash, 20 KB RAM), but with only 2 KB of RAM and 1 KB of flash to spare. That is too tight to grow. |
| Name | Not "pico-ros" | Pico-ROS is an existing library, and this project uses it. |

## 3. Architecture

Four layers, each allowed to know only the ones to its left: `core/` (tasks and topics) → `arm/` (know-how) → `ros/` (translation to ROS 2) → `app/` (puts them together). `core/`, `port/` and `boards/` know nothing about arms, so another robot, such as a drone, would replace `arm/`, `ros/` and the task list in `app/`.

```mermaid
flowchart LR
  subgraph PC["Central computer, ROS 2"]
    task["Task logic: which object, where, in what order"]
    router["rmw_zenohd router"]
  end
  subgraph ARM["Arm, STM32"]
    ros["ROS link (background loop)"]
    pick["pick_task, every 10 ms"]
    servo["servo_task, every 1 ms"]
    hw["servos and gripper"]
  end
  task <-->|"/arm/pick action"| router
  router <-->|"serial, 921600 baud"| ros
  ros -->|"pick_cmd, pick_cancel"| pick
  pick -->|"pick_status"| ros
  pick -->|"joint_target"| servo
  servo -->|"joint_state, joint_command, grip_fault"| pick
  servo <--> hw
```

| Central computer decides | Arm decides |
|---|---|
| Which object, and in what order | How to pick: raise the arm if it lies stretched out or tilted, rise, open, cross, descend, grip, check, lift |
| Where it is, in the arm's base frame (camera to arm transform) | Joint angles, path and speed |
| Whether to try again, or do something else | Opening and lift threshold from an explicit preset |
| Obstacles: the arm knows of none | When a pick has failed: empty grip, lost object, blocked joint |

| Runs | When | Priority | Baseline instructions (M3 / M4F) |
|---|---|---|---|
| `SysTick_Handler` | every 1 ms | 0, most urgent | short: wakes the tasks that are due |
| serial receive interrupt | every byte | 1 | short: stores one byte |
| `servo_task` | every 1 ms | 2 | 588 / 352, plus your servo driver |
| `pick_task` | every 10 ms | 3 | about 24,000 / 1,700 |
| `main()`, the ROS link | all remaining time | background | can never delay the tasks above |

**When the link drops**, the arm finishes the current pick. This is decided, so do not add a stop; `test/acceptance.py` pulls the cable in mid-pick and checks it. Afterwards the arm holds still, because no new command can arrive until the link is back. The result of that pick can still be fetched then.

An emergency stop is a separate matter. It must cut servo power in hardware. It also ends the pick, even if somebody only taps the button: the arm then waits for a new goal.

## 4. C interfaces

**Tasks and topics** (`core/rt.h`) are the whole OS interface:

```c
/* battery.h */
#include "rt.h"
typedef struct { float volts, amps; } battery_t;
TOPIC(battery, battery_t)                    /* makes battery_publish(), battery_read() and battery_count() */
void battery_task(void);

/* battery.c */
TOPIC_STORAGE(battery);                      /* in exactly one .c file */
void battery_task(void) {
    battery_t now = { 12.1f, 0.8f };         /* lives on this task's stack ... */
    battery_publish(&now);                   /* ... and the topic copies it, so that is fine */
}

/* app/main.c: function, unused interrupt line, priority (0 = most urgent), period in ms (0 = only on rt_wake) */
static const rt_task_t tasks[] = { { battery_task, 22, 4, 100 } };

/* any reader */
battery_t b;
if (battery_read(&b)) { /* false until the first publish */ }
```

**The other headers**

| Header | Offers | Notes |
|---|---|---|
| `arm/arm.h` | `pick_plan()`, `arm_ik()`, `arm_fk()`, the two tasks, seven topics | Metres and radians, in the arm's base frame. `pick_plan()` turns an object name and a position into a job, or returns false if it cannot be done |
| `ros/pick_action.h` | `pick_action_start()`, `pick_action_spin()` | Background only. When spin returns false the link is lost: call start again |
| `boards/board.h` | serial port, random numbers, log text, stop | Every board file implements it |
| `port/port.h` | memory pool, received bytes | The board's receive interrupt calls `port_rx_byte()` |

**For a real arm you write three functions**, called every millisecond from `servo_task`. They must return at once:

```c
bool board_servo_power_lost(void);           /* have the servos been without power since the last call, however briefly? */
bool board_servo_read(joint_state_t *now);   /* joint angles, gripper opening, gripper force. false = joints not known */
void board_servo_write(const joints_t *cmd); /* tracking is rate limited, HOLD reanchors to measured joints */
```

The driver remembers a loss of servo power until `board_servo_power_lost()` has told it, and sends no command in between. A missing reply does not tell that, and a short cut fits between two replies.

`grip_force` is in newtons, and exactly 0 while the hand is empty. Subtract the offset of the sensor and cut off its noise, also while the arm moves: with any other value the arm refuses goals and ends a pick before intentional closing, and above 0 it closes the hand after a reset. NaN means unknown, and the arm does not start before the force has been valid for 20 ms. Without a sensor, return 0.

`servo_task` does not trust every answer:

- **Servo power was gone**, even if only for a moment. The last command is void, the pick fails, and older targets no longer count. The arm holds the pose it is in and waits for a new goal. A closed hand closes again. If the servos answer again within 20 ms, no joint can have got far. So an angle counts only near the last one: up to 0.15 rad away, depending on how long the answers were missing, and 0.055 rad once it has been wrong. Until all four count, `servo_task` sends nothing, because a guess would move a joint. If that takes more than 100 ms, the encoder counts as broken, and the arm hangs limp until a reset.
- **No answer** (`false`, or an angle or an opening that is not a number). It sends nothing. A lost reply or two changes nothing else. After 20 ms the pick fails, too, and the joints may be anywhere. So they first have to answer for 20 ms without a jump, before the arm holds the pose it is in. Fingers that are up to 5 mm further apart than before go back, so a closed hand closes again. Beyond that they stay: somebody may have pulled something out. At power-up, an answer without a valid force counts as none, because the hand may hold something.
- **An impossible angle.** With power, a joint is on the way from its last angle to the last command, and turns at no more than 5 rad/s. An angle more than 0.05 rad (about 3°) away from there is wrong. `servo_task` does not use it and repeats its last command, so the arm stands still. It remembers a stop that comes meanwhile, and holds the first pose that it can trust again. A new goal waits for that pose, too. After 100 ms the encoder counts as broken: the pick fails, and the arm holds its last known pose and refuses goals until a reset. No joint turns by more than 0.2 rad for that, because the other angles may be wrong, too. If servo power fails after that, the arm has no command until the reset. It hangs limp, and a held part may fall.
- **An opening that leaps to 0.** Fingers cannot do that, and believing it would close an open hand. So the last opening counts until the 0 has lasted for 100 ms. (Fingers that were opening count as going on, but not as open.) After a reset, or 20 ms and more without an answer, `servo_task` sends nothing until then, not even to an arm whose hand was closed and empty. While the servos answer, fingers less than 2 mm apart may read 0 at once.

Some limits remain:

- Smaller errors go unnoticed, and so does an angle that runs away at less than 5 rad/s. At the next stop, the arm then goes to where this angle says it is, as fast as the servos can. A wrong opening other than 0 is believed at once.
- A joint that somebody forces to turn faster than 5 rad/s looks like one with a failed encoder.
- A wrong angle on the way to the command is believed after some milliseconds. If the joint is blocked at that moment, its right angle then looks wrong, and the encoder counts as broken.
- The same happens if somebody pushes a joint away just while its own encoder is wrong, or pushes hard against the powered servos while replies are lost. The arm then holds the last angle that it could trust, and the joint turns back there when it is let go.
- After a reset or 20 ms without an answer, and so after most emergency stops, any pose that lasts is believed, even with a wrong angle in it. The joint then goes to where that angle says it is, as fast as the servos can. So find a broken sensor before you press reset or release the emergency stop.
- After a shorter power cut, a wrong angle is believed only near the last one. But if the encoder failed just before the cut, the last one can be wrong, too: a joint that somebody had pushed away can swing back by up to about 0.55 rad.
- A single servo that loses its power, for example through a loose plug, while its angle goes on arriving, turns back to the command when it has power again. Nothing tells `servo_task` about that, unless the driver does (see M2).
- An opening that stays at 0 closes the hand, then or at the next stop. A force that stays at 0 lets a held object fall at a reset, and at a power cut if the opening read 0 as well and is right again afterwards.
- A soft object that pushes the fingers more than 5 mm apart while they have no power is not gripped again.
- If somebody pushes a joint away and lets go, it returns to its last command as fast as the servo can, even if a goal has come meanwhile. `SPEED` limits only the command.
- Under load the arm hangs a little below its command. Because it stops in the measured pose, it sinks by that much once more at every stop: after a cancel or a failed pick, at each power cut, and each time the servos do not answer for 20 ms. If a pick is canceled while the hand is still near the table, the next ones may end with "arm sinks towards the table" for that reason. A correction for steady errors in `servo_task` would end that.

## 5. What ROS 2 sees

One action server, `/arm/pick`, of type `arm_msgs/action/Pick`:

```
string object                  # bolt, cup or generic
geometry_msgs/Point position   # metres, in the arm's base frame
---
bool success
string message
---
string phase                   # approach, descend, grip, lift
float32 progress               # 0..1
```

| Situation | What the ROS client gets |
|---|---|
| Busy, joints unknown, missing or loaded hand sample, unknown preset, z below zero, nonfinite or unreachable point | Goal rejected at once |
| Picked | `SUCCEEDED`, "holding object" |
| Something gets into the hand before the first closing target, or the grip force is unknown then | `ABORTED`, "gripper not empty or force unavailable". The servo task stops the arm and prevents further opening on the first such sample; the failure stays latched for this pick, even if the force recovers before the pick task runs |
| Invalid grip force during grip or lift | `ABORTED`, "invalid grip force" |
| Nothing there | `ABORTED`, "gripper closed on nothing" |
| Object lost while lifting | `ABORTED`, "object slipped" |
| A joint is blocked for 15 s (60 s at a quarter of the speed) | `ABORTED`, "timed out" |
| At the start of a pick, the arm gets lower instead of higher, for example because a joint gives way or is much slower than the others, because somebody presses the hand down, holds the arm or lets go of it, or because it lay behind the base | `ABORTED`, "arm sinks towards the table", after a few millimetres, or about 1 cm if several joints give way suddenly. A weak arm then sinks once more (section 4). Further goals end the same way, without moving the arm, until servo power has been cut. Then lift the arm by hand, with the hand in front of the base |
| Servo power is cut, even for a moment, or a servo does not answer for 20 ms | `ABORTED`, "joint feedback lost". When the servos are back, the arm stays where it is, and an open hand stays open. One that was closed closes again, unless somebody has pulled its fingers apart |
| An encoder gives impossible angles | `ABORTED`, "joint feedback lost". The arm stands still and refuses goals until a reset. If servo power fails as well, section 4 says what happens |
| The object is so high (from about 25 cm in the simulator) that the hand cannot get above it from where it is | `ABORTED`, "path leaves the workspace", before the arm moves |
| Cancel | `CANCELED`. The arm holds the pose it is in, so a blocked or pushed arm lets go. A closed hand stays closed |
| Cable out in mid-pick | The arm disappears from ROS after 2 s. Once it is visible again, ask for the result again and you get it. A request sent while the arm is away is never answered |
| Arm reset in mid-pick | The result comes back as "unknown goal" |
| The last goal again, with the same ID | Goal rejected, although the arm is carrying it out or has ended it already. Ask for the result of this ID |

**Start the router** on the PC with the serial port and a short lease. The lease makes both sides notice a dead cable within seconds; the ROS default is a minute.

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447","serial//dev/ttyACM0#baudrate=921600"];transport/link/tx/lease=2000' \
  ros2 run rmw_zenoh_cpp rmw_zenohd
```

Only programs on this PC can reach the arm this way. With `tcp/[::]:7447` instead, ROS nodes on other computers can too, but then every device on the network can move the arm.

**The arm does not appear in ROS?** Look at the serial port first. The router says "can be reached" even for a port that does not exist or that it may not open. Put `RUST_LOG=info,zenoh_link_serial=debug` in front of `ros2 run` to see the reason. On Ubuntu your user has to be in the group `dialout`: `sudo usermod -aG dialout $USER`, then log in again. After unplugging, `/dev/ttyACM0` may come back as `/dev/ttyACM1`; the board's name in `/dev/serial/by-id/` stays the same.

Then, in another terminal:

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0     # the arm is always in domain 0
ros2 action send_goal --feedback /arm/pick arm_msgs/action/Pick '{object: bolt, position: {x: 0.25, y: 0.05, z: 0.02}}'
```

**After a disturbance on the cable.** The arm sends its status when the state of a goal changes, and each time the link comes up. Only programs that are subscribed at that moment get it, so subscribe before you send a goal. A damaged message from the PC is lost, and neither side says so. Repeat a cancel request until it is answered. A damaged message from the arm makes the router close the link ("CRC does not match" in its log), and the arm is away for about 3 s.

**If a goal is not answered**, the arm may be carrying it out, or may have done so already. Silence proves nothing, however long it lasts: the answer and the status can be lost as well as the goal. A new ID in the status topic proves nothing either, unless it is exactly yours, because other programs send goals too. So send neither this goal again nor any other one before the arm has told you what became of it:

1. Choose the ID of each goal yourself, and keep it. In Python, use `send_goal_async(goal, goal_uuid=...)`. In C++, `rclcpp_action::Client` makes up an ID and tells you only with the answer, so send the goal with a plain service client for `arm_msgs::action::Pick::Impl::SendGoalService` on `/arm/pick/_action/send_goal`. You get no goal handle this way. To stop the arm, call `async_cancel_all_goals()` of an action client.
2. Ask for the result of exactly this ID with a plain service client for `GetResultService` on `/arm/pick/_action/get_result`, and repeat the request once a second until it is answered. While the pick is running, the answer waits for its end. The arm keeps only the newest request, so it may answer another program instead of you.
3. A result tells you how your goal ended. "unknown goal" tells you only that the last goal of the arm is another one, or that it has had none since it started. If nobody, you included, has sent another goal since yours, and the arm was neither switched off nor reset, yours was lost or refused, and you can send it again. Use the same ID: if the first message arrives after all, the arm refuses the second. A reset takes the arm out of ROS for only about 0.3 s. To notice every one, check `server_is_ready()` ten times a second, from before you send the goal. If you are not sure of all that, look where the arm and the object are first. Then send a new goal with a new ID, because `rclpy` raises an error when one ID is accepted twice.

**Asking for a result again, from C++.** `rclcpp_action` sends only one result request for each goal handle, so a second `async_get_result()` waits for the lost answer for ever. Use the plain service client of step 2. `rclpy` sends a new request each time.

**Wire format, for work on `ros/`**

- An action is three services and two topics: `_action/send_goal`, `_action/cancel_goal`, `_action/get_result`, `_action/feedback`, `_action/status`. All five must exist, or ROS clients wait for ever.
- Each has the Zenoh key `<domain>/<name>/<type>_/RIHS01_<hash>`, for example `0/arm/pick/_action/send_goal/arm_msgs::action::dds_::Pick_SendGoal_/RIHS01_9452…`. Pico-ROS adds the trailing `_` and `RIHS01_`. It puts the node name in front of service names, but not in front of topic names.
- A payload is CDR: the four bytes `00 01 00 00`, then the fields in little-endian order. Each number is aligned to its own size, **counted from after those four bytes**. A string is a 32-bit length that includes the final zero, then the characters and the zero.
- A reply repeats the sequence number and client id from the request's 33-byte attachment (`answer()` does it), or ROS drops the reply.
- A goal is answered first and handed to the arm after that. If the answer cannot be sent, or the memory pool runs out while sending it, the arm stays where it is.
- The arm refuses a name whose length does not count exactly one zero, at its end.
- It also refuses the ID of the last goal that it took, so that this goal is not carried out twice when it comes again. It remembers no other ID. After another goal, after a reset, or under a new ID, a repeated goal moves the arm again. `rclcpp_action` and `ros2 action send_goal` always make up a new ID.
- `get_result` is answered when the pick ends, not when it is asked. Keep the query, answer it later, then drop it; dropping tells the client that the answer is complete.
- The arm does not know ROS time. Ignore the source time stamp that ROS shows for its messages.

**To add a message, service or action**

1. A type of your own: add the `.msg`, `.srv` or `.action` file to `ros_ws/src/arm_msgs`, list it in `CMakeLists.txt`, and run `colcon build`. Standard types are already there.
2. Print its type hashes. A standard type has its file in `/opt/ros/jazzy/share`, for example `sensor_msgs/msg/JointState.json`. An action needs the hashes of `_SendGoal`, `_GetResult` and `_FeedbackMessage`. After a change, always update the arm and the PC together: each of the three is checked on its own, so if only one side has the new result, goals are accepted and the arm moves, but the result never arrives:
   ```bash
   python3 -c "import json,sys; [print(h['type_name'], h['hash_string']) for h in json.load(open(sys.argv[1]))['type_hashes']]" \
     ros_ws/install/arm_msgs/share/arm_msgs/action/Pick.json
   ```
3. In `pick_action_start()`, clear its variable like the others and declare it: a topic with `advertise()`, a service with `serve()`. Type names look like `sensor_msgs::msg::dds_::JointState`.
4. Write the bytes with the `ucdr_…` calls as in `ros/pick_action.c`, and compare them with what ROS itself produces: `rclpy.serialization.serialize_message(msg).hex(' ')`. The shared `buf` holds 192 bytes; enlarge it if your message needs more.
5. Make the memory pool (`PORT_POOL_BYTES` in `port/port.c`, for `m3` in the `Makefile` and `BUILD.bazel`) bigger by what you add: 0.9 KB for a publisher, about 1.2 KB for a service, 5.3 KB for an action server. If it runs out, the link starts again and the arm carries on, but ROS loses that request.
6. Extend `test/acceptance.py`.

## 6. Files, build and tests

```
core/        rt.h rt.c               tasks and topics
arm/         arm.h arm.c             kinematics, motion, the pick sequence, object presets
ros/         pick_action.h .c        the ROS 2 action server
port/        port.h port.c           memory pool, serial framing and clock for zenoh-pico
             make_config.py          writes the two zenoh-pico configuration headers
app/         main.c                  task table and background loop
boards/      board.h startup.h ...   mps2 (emulated M3, M4F, M33), stm32f405, pc
             stm32f405/overrun.c     the F405's serial interrupt when a byte is lost
test/        arm_test.c              the arm logic on a PC, with simulated servos (sim.c)
             action_test.c           the action server: failed answers, repeated goals, broken names
             frame_test.c            serial framing against zenoh-pico's own
             stress.c fasttick.c     topics under constant interruption
             speed.c                 instruction counts
             trace.c                 host CSV traces for the architecture diagrams
             rig.py cable.py         emulated board, pluggable cable, ROS 2 router
             acceptance.py           the whole arm through normal ROS 2 clients
third_party/  fetch.sh changes.patch  Pico-ROS 3519af8 with zenoh-pico 1.9.0 and Micro-CDR, plus our changes
ros_ws/      src/arm_msgs            the Pick action and companion interface definitions
tools/       export_plan.py          writes the single-file form of this plan (add new files to its list)
simulation/  gazebo/                 Godot and Gazebo scenes that replay a recorded pick; each has a README
.github/     workflows/ci.yml        runs everything below on each pull request
```

**You need** (versions used): Linux, `arm-none-eabi-gcc` 13.2.1 with newlib, GCC, QEMU 8.2.2, Python 3, GNU make, git, patch. For the ROS tests also ROS 2 Jazzy with `rmw_zenoh_cpp`, the `ros2 action` command and colcon. On Ubuntu 24.04:

```bash
sudo apt install build-essential git patch python3 gcc-arm-none-eabi libnewlib-arm-none-eabi qemu-system-arm
sudo apt install ros-jazzy-ros-base ros-jazzy-rmw-zenoh-cpp ros-jazzy-ros2action python3-colcon-common-extensions   # after adding the ROS 2 apt source
```

**Build and test**

```bash
make fetch                                  # once: downloads the libraries and applies our changes
make -j4                                    # five builds, see below
make -j4 -O check                           # half a minute, no ROS needed
source /opt/ros/jazzy/setup.bash
(cd ros_ws && colcon build)
source ros_ws/install/setup.bash
make -j4 -O acceptance                      # about a minute, against real ROS 2 (if python3 is not 3.12, add ROS_PYTHON=/usr/bin/python3.12)
python3 test/rig.py m3                      # an emulated arm to play with; it prints the commands to type
```

| Build | Processor | Memory limits it is held to |
|---|---|---|
| `m3` | Cortex-M3 | STM32F103C8: 64 KB flash, 20 KB RAM. Only link-time optimisation (`-flto`) makes it fit. Its memory pool is 11 KB, the other boards have 12, and the PC build has 48 |
| `m4f` | Cortex-M4F | STM32F103CB: 128 KB flash, 20 KB RAM |
| `m33` | Cortex-M33 | STM32H503: 128 KB flash, 32 KB RAM |
| `f405` | STM32F405 with its own serial port | its own: 1 MB flash, 128 KB RAM |
| `pc` | your computer | none. Runs as a Linux program with memory-error checking on; use it with `gdb` when something misbehaves |

Run `acceptance` on an otherwise idle computer. Under load the emulated boards lose clock ticks, and goals take longer to answer.

**Bazel** builds the same firmware and downloads the compiler itself: `bazel build --config=m33 //:arm.elf` (or `m3`, `m4f`, `f405`). To run the ROS tests on that binary: `ARM_ELF=bazel-bin/arm.elf python3 test/acceptance.py m33`. It does not read `MY_ARM` (see M2 below): give it the same numbers as `--copt=-DBASE_H=0.224f` and so on.

## 7. Milestones

Do them in order. Each has a test that passes or fails; do not start the next one before it passes. For M2 to M5, `docs/design.md` is the newer document and decides where the two disagree. It moves perception and the actions that clients use to a Linux companion.

### M0. Reproduce the starting point (no hardware)

Run everything in section 6. **Done when** `check` succeeds and `acceptance` prints "ALL PASSED" five times.

### M1. A real board, still with the simulated arm

This proves the chip, the clock and the ROS link before anything can move.

- Copy `boards/stm32f405` to a folder for your board, and its lines in the `Makefile` without `-DEMULATED`. The compiler then stops until you have written what a real board needs. Set up the clock and the serial pins, and write `board_random()` (random generator of the chip), `board_log()` (a second serial port or the debugger) and `board_exit()` (stop the servos, then halt). An STM32H5 has different serial port registers from the F405.
- Check that the interrupt lines in `app/main.c` (20 and 21) are not used by anything else on your chip.
- Give `pick_task` two things that the simulated servos never asked for, while nothing can break. A ramp: today the hand goes from rest to full speed in one 10 ms step, which is about 3 g. And an early end when the hand meets something on the way down: today it presses on until the time limit ends the pick.
- Add a watchdog that only `servo_task` feeds, so a hung control loop resets the chip.
- Write `test/rig_real.py` with the same methods as `Rig` in `test/rig.py`. It opens the real serial port, reads the log, and asks a person to pull the cable or press reset. Keep `test/cable.py` in between and let it open that port instead of the board's socket, because a person cannot damage a chosen message.

**Done when** a pin toggled in `servo_task` shows 1 ms on an oscilloscope while ROS commands arrive, the watchdog resets the chip when you let `servo_task` hang, and also `pick_task` (`servo_task` must not feed it if `pick_task` has not run for 50 ms), all acceptance checks pass over the real cable, and the arm is visible in ROS again after each of 20 cable pulls and 20 resets.

### M2. Real servos

- **Before the first movement:** an emergency stop that cuts servo power in hardware and has a second contact for the processor, and a quarter of the speed (`-DSPEED=0.25f`). The time limit follows by itself: 60 s, and the longest approach then takes about 35 s with the example arm. Keep your distance all the same: the hand is sent at no more than 0.075 m/s, but it can reach 0.2 m/s for a moment, because its joints do not turn equally fast.
- Write the three functions of section 4 in a file of your own, and link it instead of `test/sim.c`. For bus or CAN servos, start transfers from interrupts or DMA and exchange only the newest values here.
- Put joint limits, directions and zero offsets in that file. A limit may keep a joint from going further out, but must let the pose pass in which the arm already is. Otherwise the arm moves when it is switched on. Measure your arm, write its four lengths and `SPEED` into `MY_ARM` in the Makefile, and add `$(MY_ARM)` to the compiler line of your board. `make check-my-arm` then tests it: the test places everything by these lengths. The emulated boards and the simulators keep the example arm, because their tests need it. An arm with different joints needs its own `arm_ik()` and `arm_fk()`; the test checks that the two agree.
- If a real servo trails its target by more than 0.1 rad (`MAX_LAG`), the path slows down to wait for it. No command runs more than 0.2 rad (`MAX_AHEAD`) ahead of its joint, so a blocked joint does not leap when it comes free.
- Do not substitute a commanded angle for measured feedback on the physical arm. Establish the startup pose before enabling motion. From a tilted or stretched pose, the first pick raises the shoulder and then moves all joints to `ready_pose()`, where the shoulder comes down only after the elbow. If no joint is more than 0.1 rad beside the upright pose, the hand goes up by 1 cm as it is and then straightens up. Only after that do the fingers open. `make check-my-arm` tries this from 900 resting poses of your arm, down to fingertips that touch the table. In some of them, somebody holds the hand up when the goal comes, and lets go. It fails if they would sink, unless they lay higher than the ready pose or the end of the approach. In all of them the hand lies in front of the base or higher than the shoulder, and so it should before the first pick. From behind the base, an arm whose elbow bends far backwards goes down first. Then the pick ends after a few millimetres, and you have to cut servo power and lift the arm by hand.
- Return `false` from `board_servo_read()` until every servo has answered once, when one has not answered for 10 ms, and while servo power is off. After that, only new answers count. A `false` also makes the last command void: the driver must not repeat it, neither from the buffer of its bus transfers nor to a servo that starts up later.
- Let the second contact of the emergency stop and a monitor of the servo supply trigger an interrupt that sets a flag. `board_servo_power_lost()` returns the flag and clears it, but it stays set while the power is off. As long as it is set, `board_servo_write()` sends nothing. Give this interrupt the priority of `servo_task` (2), so that it cannot come between two steps of these functions. That is how the controller learns that its last command is void, even if somebody has only tapped the button and capacitors have carried the servos over it.
- The servos have to forget that command, too. Stop the pulses of PWM servos in this interrupt, because the timer goes on repeating the last one. But let a pulse that has begun finish: a shorter one is another angle. Switch off the torque of bus servos that keep their target. If a servo says that it has restarted or has let go by itself, treat that like a loss of power.
- Ask each servo at least 200 times per second. Below 100, a joint that somebody pushes may look like one with a failed encoder. Do not filter the angles: a filter hides the leap that gives a wrong one away. If the servos have a speed limit of their own, set it to 5 rad/s. `servo_task` relies on no joint being faster, and then no fault can make the arm hit harder.
- Does a joint settle beside its command? Then `servo_task` needs a correction for such steady errors (in `pick_task` it would only work during a pick), because a pick times out when the hand comes to rest more than 3 mm beside its goal. For the yaw or the shoulder that is 0.7° at 23 cm, and 0.5° at 33 cm. A wider tolerance would only close the hand beside the object.

**Done when** switching on does not move the arm, the emergency stop works with the processor halted, releasing it does not move the arm either, not even after a tap on it in the middle of a pick, every joint follows a slow ±10° sweep within 2°, the hand comes to rest within 3 mm of its command by the joints' own reading, also with a load (`pick_task` waits for that, or times out), and it reaches 10 marked points within 5 mm.

### M3. Real picks

- Fill `grip_force` from the gripper's motor current, its load reading or a sensor. Without it the arm cannot tell a grip from an empty hand. A motor also draws a lot of current when it starts to turn. Leave that out, or the arm takes it for a grip and lifts before the fingers have closed.
- Add your objects to `presets[]` under names of their own, with their opening and force. The tests and the simulators need the three that are there. Then raise `SPEED` step by step, up to 1.
- After a reset, the hand stays closed only if it feels a load before the arm starts. A motor current is zero until the gripper gets a command, so with that a reset drops the part. After a power cut, return NaN until the current is right again. Otherwise a goal that comes first opens the loaded hand.

**Done when**, commanded from ROS, 18 of 20 picks from 5 marked spots succeed, 5 of 5 picks of an empty spot report "gripper closed on nothing", and a pick with the cable pulled half-way still finishes.

### M4. The central computer

- Let the arm publish `/joint_states` (`sensor_msgs/msg/JointState`) at 50 Hz from the background loop, so that RViz and TF show it. A trial in emulation showed:
  - Its hash is `a13ee3a330e346c9d87b5aa18d24e11690752bd33a0350f11c5882bc9179260e`. Five names, the gripper opening in metres, the grip force in newtons as its `effort`, NaN for efforts that are not measured.
  - The arm sends the time stamp as zero. A small node on the PC sets it on arrival, a few milliseconds late, and republishes for `robot_state_publisher`, which needs a valid stamp for TF.
  - It takes 11.5 KB/s of the cable, whether or not anyone listens. That is an eighth of 921600 baud but all of 115200 baud, where goal answers slowed from 40 ms to between 250 and 800.
  - It takes 0.9 KB of the memory pool, so make the pool 1 KB bigger. That still fits an F103.
- Write the ROS 2 node that takes an object's position from the camera, converts it to the arm's base frame with tf2, sends the goal, and reconciles its UUID and physical state before any retry.
- Add a launch file that starts the router with the settings of section 5, and stops with a clear message if it cannot open the serial port.

**Done when** RViz moves in step with the real arm, and "pick the cup" from a camera detection works 9 times out of 10.

### M5. More skills

- Start with the motion and the release behind `/arm/place`, the companion's action. Permit a new pick only after verified release. The current simulator requires a zero-load reading and has no release action.
- A skill is a function in `arm/` with tests in `test/arm_test.c`, and an action in `ros/`. It must not be a second task: `joint_target` has one writer (rule 2), so one task runs all skills and accepts one command at a time.
- Each further action server costs about 6 KB of RAM (5.3 KB from the pool, 0.6 KB fixed), so raise `PORT_POOL_BYTES`. On an F103 that does not fit; there, use one action with a skill name in the goal.

**Done when** "pick, place there, pick the next" runs 20 times in a row without a person.

### Later, if needed

Generate the message code from `.msg` files instead of writing it by hand. Use Ethernet on an STM32H563 instead of serial. Move the servo loops to one small board per joint.

## 8. Known traps

Almost all of these cost a failure during development. The code already handles them; this is why it looks the way it does.

| Symptom | Cause | What the code does |
|---|---|---|
| The router ignores every serial packet | Zenoh's serial checksum is not the usual CRC-32. It uses the constant 0x04C11DB7 with right shifts, so CRC hardware and standard libraries give other values | Own table in `port/port.c` |
| Router log: "Recv buffer is too small" | The ROS router refuses a serial link with packets under 1500 bytes | `BATCH_UNICAST_SIZE` is 1500 and the receive buffer 2048. Our own serial framing needs no packet buffers; the library's needs about four of 1.5 KB |
| Connecting never returns | `_ZP_EXECUTOR_MAX_NUM_FUTURES` differs from `Z_RUNTIME_MAX_TASKS` | Both are 8; `port/port.c` does not compile if they differ |
| The link starts again and again, and the board log says the memory pool is full | Too little memory, for example after adding a publisher. zenoh-pico does not survive a failed allocation everywhere: goals went unanswered or the board crashed | `z_malloc()` never returns NULL. It jumps back to `main()`, which starts the link again with an empty pool; the tasks carry on. Raise `PORT_POOL_BYTES` |
| Messages cross the cable although nobody listens | `INTEREST` is switched off in `port/make_config.py`. It would prevent that, but takes 7 KB of flash and 1.4 KB of the memory pool | Off on purpose. Switch it on for a chip with room to spare |
| Undefined `_sbrk` or a missing handler with `-flto` | Link-time optimisation drops functions that only the C library or the hardware calls | Mark them `__attribute__((used))` |
| Odd failures after a change of settings | A zenoh-pico setting missing from the template silently becomes 0 | `make_config.py` stops at any setting it does not know |
| On a PC build the arm is visible, but goals are never answered | zenoh-pico reads two bytes in one C expression, and the compiler may swap them | Patched in `third_party/changes.patch` |
| The arm vanishes from ROS when nothing is happening | Pico-ROS's own loop sends a sign of life only when a message arrives | Own loop, `service_link()` |
| A pulled cable goes unnoticed for a minute | The router's default lease is 60 s | Start the router with `lease=2000` |
| Crash after reconnecting | The memory pool is emptied for each new connection, so old Zenoh handles point into nowhere | `pick_action_start()` clears and declares everything again |
| The arm stays away after the cable is put back, or it is visible but deaf (found with a cable that damages or loses one message) | A disturbed handshake ends when `zp_clock_elapsed_ms_since()` gives 0. Ours gave 49 days once the limit had passed. zenoh-pico also took any message for the router's last answer | It gives 0 for a moment that has passed, as in zenoh-pico's own ports, and `changes.patch` makes the handshake fail, so the arm tries again. One case is left: if a whole message of the arm is lost in the 25 ms after the handshake, the router never learns of one service, and neither side notices. Pull the cable for more than 3 s then |
| Fault with CFSR 00080000 | A float was used before the floating-point unit was on | `Reset_Handler` switches it on first |
| Hard fault without a debugger attached | Semihosting output stops at a breakpoint instruction | Only the board files for the emulator use it: `mps2`, and `stm32f405` with `EMULATED` |
| `malloc` returns NULL | On purpose: there is no C heap that could grow into the stack | Use the pool, in the ROS link only |
| Serial bytes lost (seen coming, not suffered) | A task has the same priority as the serial interrupt, or a higher one | Priority 1 is kept for the serial interrupt |
| The board freezes after a lost byte (seen coming, not suffered) | A receive overrun raises the serial interrupt as well. Left uncleared, it comes back at once, and no task runs until the next byte arrives | `boards/stm32f405/board.c` clears it by reading SR and then DR, and `overrun.c` next to it tests that, because the emulator never loses a byte. Every new board file has to do the same; an STM32H5 needs `USART_ICR`, and there the freeze would be permanent |
| The arm leaps on some paths | Above the base, behind the base, and at full stretch a small step of the hand needs a large joint move | `arm_ik()` refuses those places, and the path waits for a joint that falls behind |
| The arm leaps when servo power comes back (seen in simulation) | It sagged without power, and the last command is from before the cut | `servo_task` starts again from the measured pose and skips the targets published before that (`stale`) |
| After a tap on the emergency stop, the arm finishes the old pick (seen in simulation) | The cut was shorter than the time for which lost replies are tolerated | The driver remembers every cut: `board_servo_power_lost()` |
| After a cancel, the arm springs back by 0.3 rad (seen in simulation) | An encoder was wrong for a moment, somebody pushed the arm meanwhile, and the stop held the pose from before | A stop has no pose. `servo_task` remembers it and holds the next pose that it can trust (`stop`) |
| A reset opens a loaded hand (seen in simulation) | Holding the measured opening leaves no squeeze | At start-up `servo_task` commands "closed" if it feels a load, even if that is only a touch |
| ROS over TCP answers in 42 ms instead of 0.6 ms | Small packets are held back (Nagle's algorithm) | If you move to Ethernet, set `Z_FEATURE_TCP_NODELAY` to 1 |
| Bazel applies the patch to the wrong file | It needs a `diff --git` line before each file | Keep those lines in `changes.patch` |
| Bazel 9.0 cannot load the Arm compiler package | `toolchains_arm_gnu` 1.1.0 predates it | `.bazelversion` pins 8.7.0 |
| `import rclpy` fails | ROS 2 Jazzy needs Python 3.12 | `make acceptance ROS_PYTHON=/usr/bin/python3.12` |

## 9. Measured numbers

Emulation results. The flash size and the fixed RAM are those of the current controller, everything else is from before the control changes. Remeasure timing, memory and the expanded joint target on each target. The emulator counts instructions rather than cycles.

| What | Result |
|---|---|
| OS core (`core/rt.c`, Cortex-M3) | 300 bytes flash, 12 bytes RAM |
| Whole firmware, with simulator and log text | 64 KB flash on M3 with link-time optimisation, 73 to 74 KB on the others without |
| RAM on an F103 | about 18,800 of 20,480 bytes: 15,700 fixed (11,264 of them the ROS memory pool) and up to 3,100 of stack |
| ROS memory pool in use | up to 10,504 bytes in normal work, 11,880 when flooded with the longest messages |
| Publish / read a 20-byte topic | 17 / 23 instructions on M3, 17 / 13 on M4F |
| Joint angles for a position (`arm_ik`) | 7,375 instructions on M3, 535 on M4F |
| ROS goal answered, 921600 baud | median 13 ms on M3, 15 ms on M33 |
| ROS goal answered, 115200 baud | median 40 ms |
| Cable pulled | ROS notices after 2.0 s; the arm finishes its pick |
| Cable back in / board reset | in contact again after about 1 s / 0.4 s |
| Topics under stress, 60,000 reads | typed topic 0 corrupted, plain shared variable 4,953, pointer to the sender's stack 46,145 |
| Serial framing, 40,000 random packets each way | 0 wrong, and all 40,000 damaged packets rejected |
| Memory requests of the link failing at random, 84 times | the link started again each time, no crash, and every accepted pick finished |
| Arm logic, 1,500 random picks | all ended with a clear result; no joint target moved more than 0.08 rad in 10 ms |
| Five minutes of non-stop commands (219 goals) | all answered correctly, link never lost, memory use did not grow |

## 10. Not tested yet

- **Real chips.** The F405 board file lacks the clock set-up (it refuses to build without `EMULATED`), and its pin set-up has never run on a chip. No STM32H5 board file has been written. The M3 and M33 results are for the processor cores and memory sizes of an STM32F103C8 and an STM32H503, not for their serial ports, clocks and other peripherals.
- **Real servos, gripper and grip sensing.** Link lengths, speeds, openings and forces are example values.
- **Electrical noise, long cables, and runs longer than five minutes.**
- **ROS 2 versions other than Jazzy.**

## 11. Open questions

Use the default until the owner of the arm answers.

| Question | Default |
|---|---|
| How many joints, what lengths, which servos (pulse, serial bus, CAN)? | Four joints and a gripper with example lengths; servo driver not written. The CAD shows MG996R and MG90S servos, which report neither position nor load. M2 and M3 need both, so decide before printing the brackets |
| How does the gripper feel an object: motor current, sensor, nothing? | A force value arrives with the joint state. The CAD shows a piezo film, which feels a touch but not a lasting grip |
| How heavy is the heaviest object, and how far out? | Not decided. By the shapes and densities in the CAD, holding 100 g at 240 mm takes about 7.7 kg·cm at the shoulder, 5 of them for the arm itself. That is about 70 % of the most an MG996R can do at 6 V, and more at 4.8 V, for as long as the arm holds the object. Allow for about three times the holding torque, or add a spring |
| Is the hand in line with the arm? | The controller takes that for granted. In the CAD the hand sits 5.4 mm beside the plane of the arm and 16 mm nearer to the base, so it would miss every point by about 17 mm. Change the CAD, or give `arm_ik()` and `arm_fk()` both offsets |
| How wide may the base be? | The controller only keeps the fingertips 80 mm away from the yaw axis (`R_MIN` in `arm/arm.c`), and not even that while it raises the arm before a pick. The CAD shows a box of 160 × 160 mm, 150 mm high, and the hand can hit it. Print a narrower one. Or put the hand in line (see above) and raise `R_MIN` to about 140 mm: the gripper servo hangs 20 mm nearer to the base than the fingertips, so the corners need 133 mm |
| Which board? | An STM32H5 Nucleo board |
| Serial cable or Ethernet to the PC? | Serial at 921600 baud |
| Who converts camera positions to the arm's base frame? | The planned Linux companion |

## Licences

`make fetch` and Bazel download the libraries; they are not included here. Pico-ROS is BSD-3-Clause, zenoh-pico is Apache-2.0 or EPL-2.0, Micro-CDR is Apache-2.0. `changes.patch` quotes a few lines of the first two.
