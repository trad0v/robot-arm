# Autonomous tabletop arm • wrist sensing and pick by ID

**Design revision • 26 December 2026**  
This section defines the target design. It supersedes conflicting mechanical assumptions and future milestones in the baseline plan. Sections 1–11 in [PLAN.md](../PLAN.md) and the firmware sources describe the existing coordinate-based simulator. The ROS package declares `CanPick` and `PickObject`. The interfaces for `/arm/scan`, `/arm/objects` and `/arm/place`, all servers of the companion and the physical drivers remain planned.

## Mechanical integration

Open `robot-arm-sensor.sc` for the full assembly. `sensor-cover.step` isolates the replacement GripCover, sensor board and six component envelopes in the original design coordinates. Replace the existing cover when importing the STEP. The SC archive omits the old cached geometry so the editor can rebuild the feature history. Verify regeneration in SolidCraft before fabrication.

| Parameter | CAD value or decision |
|---|---|
| Shoulder–elbow / elbow–wrist | 135 / 130 mm. Replace the simulator's 200 / 180 mm only in the calibrated hardware model. |
| Shoulder datum | Hs = 80 mm in CAD. Measure the actual base-to-table transform including the pedestal. |
| Controlled joints | Yaw, Shoulder, Elbow, WristPitch. Retain WristRoll in CAD and mechanically constrain or actively hold it at calibrated zero for four-axis operation. GripDrive is separate. |
| GripCover | Original 41.15 × 72 × 1.8 mm plate with two integral mounting posts. Keep the original cover screw holes. |
| PCB | 30 × 20 × 1.6 mm. Four Ø2.2 mm holes on a 22 × 11 mm pattern. From the low Y, low Z corner the centers are at Y = 4, 26 and Z = 4, 15 mm. |
| Attachment | Four proposed M2 × 6 thread-forming screws into Ø1.6 × 6 mm blind pilots. Test pilot fit on printed material and verify head and tool access before assembly. |
| Adjustable parameters | pcb_t sets board thickness, pcb_z sets the lower edge above zg, lens_len sets barrel length. Recheck clearances after changes. |

The board faces local +X along the fingers. In the reference model the board back is at GX, its lower edge is at zg + 20 mm and its left edge is at yr. The negative jaw crossbar spans up to zg + 17.1 mm, giving 2.9 mm nominal vertical clearance under the PCB. Both posts are on the positive Y side. Verify actual jaw sweep, flex, cable routing, fasteners and wrist motion with the complete assembly.

RGB front surface and depth window centers relative to (GX, yr, zg) are (10.9, 11, 30) and (3.9, 21, 30) mm. These are mechanical references only. The camera, ST VL53L9CX-style depth module and flex connector are provisional envelopes. Select the actual packages and validate optics, PCB layout, power, interface and thermal requirements before ordering. Route the flex away from the sliding jaw with strain relief and a wrist service loop.

## Observation and grasp

1. Start with a stationary table and separated objects. At each observation pose, settle the joints, record encoder positions and timestamp the exposure. Calibrate camera intrinsics, camera-to-hand and depth-to-camera transforms. Use measured joint angles to project observations into arm_base.
2. Fit the table plane, separate raised clusters and estimate footprint, height and uncertainty. Use known heights for RGB-only tests. Evaluate depth at multiple distances against measured samples.
3. Assign a numeric ID to each track. Maintain it across views. Retire ambiguous tracks and never transfer a lost ID to a different object. Persist a monotonic ID counter across restarts or require a fresh session before accepting IDs.
4. Check reachability of the grasp point with calibrated joint limits. Separately check jaw opening and alignment, finger clearance, approach, descent and lift. Validate the swept volume against the table and other objects. A reachable object can still be impossible to pick.
5. Inspect from a standoff before descending. The offset optics may lose sight of the grasp center close to contact. Measure the visibility limit with both jaws open and closed. Abort on ambiguous identity or excessive uncertainty. Use jaw travel and sustained force sensing to verify contact and retention.
6. Regulate grip locally. The existing force threshold only triggers lifting. Do not treat a piezo contact transient as a sustained force measurement. The simulator blocks new picks on a nonzero or invalid load reading. Physical hardware still needs validated occupancy sensing, including across resets.

## ROS 2 contract to implement

Run perception and the public actions on the arm's Linux companion. Keep the existing STM32 /arm/pick coordinate action as the internal executor during bring-up. The companion is its sole command client. Never pass a numeric ID in the grip preset string. Derive a validated profile from measured geometry and tested object limits. Reject unsupported grasps.

| Endpoint | Contract |
|---|---|
| /arm/scan | Action with empty goal. Move through observation poses and publish the resulting revision. |
| /arm/objects | Topic with stamped arm_base frame, revision and tracks. Each track includes uint32 ID, last_seen, position, dimensions in metres, orientation in radians, confidence, valid, reachable, graspable and reason. |
| /arm/can_pick | Read-only service. Return the last assessment without motion. A stale or missing track has valid=false. |
| /arm/pick_object | Action. Reobserve and revalidate the requested ID, then approach, close, verify and lift. |
| /arm/place | Action. Place the held object at a specified support point in arm_base and verify release. |

### Interface sources

- [CanPick.srv](../ros_ws/src/arm_msgs/srv/CanPick.srv) reports whether the observation is valid, the point is reachable and the grasp is feasible. The answer is advisory.
- [PickObject.action](../ros_ws/src/arm_msgs/action/PickObject.action) accepts only the track number. Revalidate identity, clearance and current load immediately before dispatch.
- [Pick.action](../ros_ws/src/arm_msgs/action/Pick.action) accepts a base-frame point and a known preset. Its feedback carries only phase and progress. Until separate force telemetry exists, the companion should send NaN for unavailable force.

The first integration can use a fixed observation pose and stationary objects. Moving the wrist for a scan will require a motion interface and timestamped joint feedback. Until those exist, do not assume a live wrist transform. The STM32 executes the entire accepted trajectory locally. Any last visual correction must happen before dispatch.

Reserve ID 0 for no known held object. Treat UNKNOWN_STATE as requiring reconciliation. Forward cancellation to the active controller and confirm the outcome. A disconnected STM32 may finish its accepted pick under the existing policy. Retrieve that goal's result and reconcile physical holding state before sending another command. Never retry blindly.

### First integration test

Run once the companion servers exist.

```bash
ros2 service call /arm/can_pick arm_msgs/srv/CanPick '{object_id: 32}'
ros2 action send_goal --feedback /arm/pick_object arm_msgs/action/PickObject '{object_id: 32}'
```

Use a test scene with ID 32, an oversized reachable object and an unreachable object. Verify all three assessments. Move 32 between query and execution, then occlude it and introduce a lookalike. Require a fresh matching track or an explicit failure. Confirm that a second goal cannot open a loaded gripper. Test lift, cancel, disconnect, recovery and place with the hardware stop available.

---

