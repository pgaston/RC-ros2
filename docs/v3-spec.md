## Problem Statement

_All v2 issues were archived when this spec was written (label `v2`, closed as not planned). Issue numbers below refer to them for background._

The car's perception rests on the RealSense: visual SLAM for the pose and nvblox for the obstacle grid. That chain is the most fragile part of the system. The camera stalls without leaving the USB bus, visual SLAM loses tracking and jumps the pose, and the Perception watchdog exists mostly to catch these failures and restart the camera. The camera's obstacle model is a fixed height band (7–50 cm), so it can't tell a slope from a wall or short grass from a rock (#44). It also sees only forward, so a planned reverse drives into space nobody has looked at (#22). The car now has a Unitree L2 lidar with a built-in IMU, bench-tested in #50: a 12 Hz cloud of about 4900 points per message and 250 Hz IMU. Separately, the drivetrain is an open-loop ESC driven by PWM pulses from the PCA9685: the car can't measure wheel speed or see its battery voltage (the Jetson's own supply rail sags only when the pack is nearly empty), so a flat battery shows up only as the car slowing down.

## Solution

v3 makes the L2 the car's only perception sensor. Its cloud and IMU drive lidar-inertial odometry with loop closure, and the car navigates in the map frame (ADR-0002). The same cloud builds an elevation map, and Traversability from that map is the costmap Nav2 plans and follows on. The camera leaves perception completely. Its colour images are recorded so the L2 points can be turned into a Colorized cloud for viewing, offline if it can't be done live. The v2 camera perception stack is removed outright. A VESC replaces the ESC on the Traction joint. It also monitors the battery and publishes a Low battery event when the pack voltage drops below a threshold. Milestone 1 is done when the car meets #1's acceptance run (drive to a clicked Goal indoors, on the patio and on grass) on the L2 alone. The Colorized cloud is milestone 2. Milestone 3 builds on milestone 1 so the car runs on its own: Exploration of an operator-drawn area, a Return to the last spot with strong wifi when the operator link is lost, and a Return to Home on Low battery. Milestone 4 saves an explored map and loads it in a later run: loading starts Localization in that map, and if it succeeds the car carries on in the saved map, with its Home, its explored area and the places it has already seen.

## User Stories

### Milestone 1: drive on the L2

1. As an operator, I want to click a point and have the car drive there indoors, on the patio and on grass, as in #1, with the L2 as the only perception sensor.
2. As an operator, I want the clicked point held as a Goal in the map frame, so that it stays on the spot I clicked through a long drive.
3. As an operator, I want a small Correction mid-drive to leave the drive going, and a large one to make the car replan, so that loop closure never sends the car somewhere I didn't click.
4. As an operator, I want the car to drive up gentle slopes and over short grass and rugs but avoid curbs, steps, rocks and steep drops, so that the same Goal works indoors and outdoors without retuning a height band.
5. As an operator, I want obstacles behind and beside the car in the costmap too, so that a Recovery doesn't back into something (#22).
6. As an operator, I want Goals rejected until the L2 pose, the map → base_footprint transform and a costmap are present and the Perception watchdog reports healthy, so that early clicks fail loudly, as in v2.
7. As an operator, I want the car held whenever the L2 cloud, its IMU, the odometry or the costmap goes stale, and the L2 bring-up restarted when one stalls, so that a lidar or Ethernet fault stops the car the way a camera fault does now.
8. As an operator, I want an odometry failure (a jump in odom) to cancel the Goal and restart the bring-up, and a Correction (map → odom) not to, so that loop closure never counts as a failure.
9. As an operator, I want to see the L2 cloud, the elevation map, the costmap and the path live in Foxglove and Vizanti, so that I can tell why the car chose a route.
10. As an operator, I want the L2's mount pose to be part of Vehicle geometry, so that moving the L2 is one measured edit and every derived value follows.
11. As an operator, I want teleop, the Velocity mux, the Goal relay status topic and the Recovery to behave as they do today, so that v3 changes perception and the traction drive and nothing else.
12. As an operator, I want the Traction joint driven by the VESC at the commanded wheel speed, so that the car's speed no longer depends on hand-calibrated ESC pulse ticks.
13. As an operator, I want the battery voltage published continuously, so that I can see it in Foxglove and Vizanti.
14. As an operator, I want a Low battery event published once when the voltage falls below a configurable threshold, so that I know to stop and charge, and so that a later behaviour can react to it.

### Milestone 2: Colorized cloud

15. As an operator, I want the camera's colour images recorded alongside the L2 cloud and IMU, so that a run can be colourised afterwards.
16. As an operator, I want a Colorized cloud of a recorded run, built offline if not live, so that I can see the place the car mapped in colour.
17. As an operator, I want the Colorized cloud to use the loop-closed map, so that colours from different passes of the same place line up.

### Milestone 3: on its own

18. As an operator, I want to draw an area in Vizanti and press Explore, and have the car drive to the edges of what it has seen inside that area until the whole area is mapped, so that I don't have to click every Goal (#43).
19. As an operator, I want Exploration to report how many frontiers are left, skip a frontier it got Stuck on, and say when it is done, so that I know whether the area is mapped.
20. As an operator, I want an operator Goal, Stop or teleop to end Exploration at once, so that I can take over any time.
21. As an operator, I want the car to hold when the operator link is lost, and if it stays lost, drive back to the most recent spot where the wifi was strong and wait there, so that I can reach it again without walking out to find it (#42).
22. As an operator, I want queued teleop that arrives in a burst after a weak-wifi spot to be dropped, so that the car never acts on stale commands (#42).
23. As an operator, I want Low battery to stop whatever the car is doing (Exploration, a Goal, a Return to strong wifi) and drive it Home, so that it doesn't run flat somewhere I have to fetch it from.
24. As an operator, I want Home to be where the run started unless I set it or a loaded Saved map brings one, so that the car always has somewhere to go back to.
25. As an operator, I want every change of Mode, and the reason for it, on a status topic, so that I can see why the car stopped exploring or is heading Home.

### Milestone 4: Saved maps (#34)

26. As an operator, I want the map saved automatically when an Exploration finishes as done, so that a completed exploration is never lost because I forgot to save.
27. As an operator, I want to also save the current map under a name from Vizanti at any time, so that I can keep a partly explored area.
28. As an operator, I want a Saved map to include its Home, the strong-wifi poses and what Exploration has seen, so that a loaded map is as useful as the run that made it.
29. As an operator, I want loading a Saved map to start Localization in it, so that the car knows where it is in that map without me driving it around first.
30. As an operator, I want Localization to try the saved Home first and accept a rough pose I tap in Vizanti, so that it works when I start the car somewhere else.
31. As an operator, I want a failed Localization reported, with the car carrying on in a fresh map, so that it never drives in a map it isn't sure it's in.
32. As an operator, I want Goals, Exploration and Returns refused while Localization is in progress, so that nothing drives on a guessed pose.
33. As an operator, I want the loaded map's Traversability to let the car plan through areas it saw in an earlier run, while live L2 data still wins where something has moved, so that a moved chair isn't driven into.
34. As an operator, I want Exploration in a loaded map to carry on from what was already seen, so that a second run fills in the gaps instead of starting over.
35. As an operator, I want to save again to update the Saved map with what this run added, so that the map grows over runs.

## Implementation Decisions

- **Sensors.** The L2 over Ethernet, as in #50's bench launch: `unitree_lidar_ros2`, `work_mode` 0, `enP8p1s0` at 192.168.1.2. The RealSense runs colour only, with no depth, emitter splitter, visual SLAM or nvblox.
- **Frames.** `map → odom` from loop closure, `odom → base_footprint` from LIO, and the L2 rigidly attached to `base_link` through Vehicle geometry. The driver's own `unilidar_imu_initial → unilidar_imu` attitude TF does not belong on the car's tree: v3 drops or remaps it (the driver always broadcasts it). The bench launch's chain stays for bench use.
- **Odometry and loop closure.** A lidar-inertial odometry plus a loop-closing back end, running on the Jetson. Candidates: Point-LIO and FAST-LIO2 for odometry, and a pose-graph back end over their keyframes, or a single package that does both. Chosen by comparing candidates on recorded bags (see Testing) for drift, CPU/GPU load and how they recover from fast turns. Because of milestone 4, the chosen back end must also save its map, load it, and localize in it, at least from a rough prior pose. The choice gets an ADR if it locks us in.
- **Map frame (ADR-0002).** Goals, the global plan and the global costmap live in map. The local costmap and the elevation map are rolling windows in odom. A Correction above about 0.3 m during a drive makes the Goal relay replan; smaller ones are absorbed by the Path follower.
- **Elevation map → Traversability → costmap.** A GPU elevation-mapping node (candidate: elevation_mapping_cupy) builds a height grid around the car from the cloud and the LIO pose. Traversability comes from step height, slope and roughness against limits derived in Vehicle geometry (wheel radius, ground clearance, measured climb ability). Nav2 reads Traversability as a costmap layer in both costmaps. It replaces nvblox's occupancy grid and the obstacle band lower edge.
- **Perception bring-up.** Becomes the L2 bring-up: the driver, odometry, loop closure and the elevation map. Its interface is the L2 transport, the mount pose from Vehicle geometry and the robot frame. Camera profile and camera reset go away.
- **Perception watchdog.** Same role and states. Streams become the L2 cloud (12 Hz), the L2 IMU (250 Hz), LIO odometry and the costmap. Camera reset logic goes. The pose judgement splits: a jump in odom is a failure, a Correction is not.
- **Goal relay.** Admission needs the map → base_footprint transform instead of odom. Goals are transformed into map, orientation still discarded. Replans on a large Correction.
- **Removed outright.** Visual SLAM, nvblox, the emitter splitter (`realsense_splitter`), the depth Perception bring-up and its camera-only launch, and the depth-specific watchdog streams. From the moment this lands until milestone 1 passes, the car drives only by teleop.
- **VESC on the Traction joint.** The Hardware interface commands traction through the VESC (USB or CAN) as a wheel speed (eRPM from the wheel radius and gear ratio in Vehicle geometry) instead of ESC pulses. The steering servo stays on the PCA9685. The Hardware interface's interface is still the ros2_control block in the URDF. The VESC's measured speed is exposed as the Traction joint's velocity state but is not fused into odometry in milestone 1.
- **Battery.** The VESC's input voltage is published continuously as `sensor_msgs/BatteryState`. Below a configurable threshold, held for a few seconds so a load sag doesn't trigger it, a Low battery event is published once on a latched topic, and published again only after the voltage has recovered above the threshold plus a hysteresis. The threshold is a parameter, TBD once the pack is chosen. Nothing acts on the event in v3.
- **Unchanged.** Steering controller, Velocity mux, teleop, Recovery, Arrival, Smac Hybrid forward-only planner and Regulated Pure Pursuit.
- **Mode manager (milestone 3).** One owner decides what the car is doing: idle, operator Goal, Exploration, or Return (to strong wifi or to Home). It runs one Mode at a time and sends every Goal through the Goal relay, which stays the only NavigateToPose client. Priority: teleop (through the Velocity mux) > Return Home on Low battery > Return to strong wifi on Link loss > operator Goal > Exploration. A higher Mode cancels a lower one. A finished or failed Return waits; nothing resumes automatically. Every change goes on `/mode/status` with a reason.
- **Exploration (milestone 3, #43 updated for v3).** Frontiers are the boundary between known and unknown cells in the Traversability map, in the map frame, clipped to the operator's area (a Vizanti bounding box). The rest of #43 still applies: Goals a little inside known-free space, each passing #41's leg and turn checks, a frontier blacklisted after Stuck, and done when none are left. Because the elevation map is a rolling window, Exploration keeps its own record of seen cells in map. That replaces #43's nvblox-decay worry. It needs the route chaining and the leg and turn checks from #41 (archived with v2), rebuilt for v3.
- **Link loss and Return to strong wifi (milestone 3, #42 updated for v3).** A link watchdog decides operator link up or down from the signals #42 lists, measured at the edge of range. Link loss holds the car through the Velocity mux and cancels the Goal. While driving, the car records poses with strong wifi signal in map, at most every ~0.5 m. If the link is still down after a timeout, it Returns to the most recent one through those recorded poses (explored ground only), then waits. One attempt per loss; Stuck abandons it. With ADR-0002 the recorded poses are in map, so they hold through a long run.
- **Home and Return Home (milestone 3).** Home is the car's pose at the first moment the map exists, unless the operator sets it (a Vizanti pose tool). On Low battery the Mode manager cancels the current Mode and Returns Home through the Goal relay. It goes even without wifi: a flat battery is the bigger risk.
- **Saved map (milestone 4, #34 decided for v3).** A named directory on a mount that persists outside the container (as `~/.ros` does today). It holds the loop-closure back end's own map for Localization, the Traversability map in map frame, Home, the strong-wifi poses, Exploration's seen record and its area. Save and load are services, with Vizanti buttons. An Exploration that ends as done saves automatically. Ending any other way (Stop, an operator Goal, Low battery, Link loss, Stuck) does not. The automatic save updates the Saved map that was loaded, or, in a fresh map, creates one named by date and time. The previous version of a Saved map is kept as a backup, so an automatic save never destroys the only good copy. The result (saved under which name, or why not) goes on `/mode/status`. #34's v2 plan (drive in odom, save the visual SLAM map beside it) is no longer needed: under ADR-0002 the car already drives in map.
- **Localization (milestone 4).** Loading is allowed only at the start of a run with the car still. The back end localizes against the Saved map, first assuming the car is at the saved Home, then from a pose tapped in Vizanti (`/initialpose`), then globally if the package can. If it succeeds within a timeout, the loaded map becomes the map frame and its Home, poses and seen record apply. If it fails, the car carries on in a fresh map and says so. Status goes on `/localization/status`: localizing, localized, failed. The Goal relay admits nothing while localizing. A loaded map keeps growing as the car drives; only an explicit save writes it back.
- **Saved Traversability as a prior (milestone 4).** The global costmap starts from the Saved map's Traversability, and live L2 Traversability overrides it wherever the car sees. The local costmap is live only.
- **Colorized cloud (milestone 2).** Needs camera intrinsics, a measured camera → L2 extrinsic, and timestamps that line up. Built offline from a bag of colour images, cloud and the loop-closed trajectory first; live only if the Jetson has room.

## Testing Decisions

- **Bags first.** Until the L2 is mounted (expected 2026-12-14), develop against handheld recordings: the L2 held at roughly its mount pose, carried indoors and on the patio, recording `/unilidar/cloud`, `/unilidar/imu` and colour images. Odometry and loop-closure candidates are compared on the same bags.
- **Goal relay seam, kept.** `test_goal_relay_policy.py`, `test_goal_relay_node.py` and `test_goal_relay_real_nav2.py` move to the map frame and add one case: a Correction above the threshold during a drive triggers a replan.
- **Perception watchdog policy, kept.** `test_perception_watchdog_policy.py`, `test_pose_monitor.py` and `test_perception_watchdog_node.py` (with `fake_perception.py`) switch to the L2 streams, and add cases for "odom jump = failure" and "Correction = not a failure".
- **Vehicle geometry test, extended.** The L2 mount pose and the Traversability limits are derived values with the same single-source assertion.
- **Low battery policy.** A pure-function unit test like `test_velocity_mux_policy.py`: no event above the threshold, one event after the hold time below it, no event for a short sag, none repeated while low, and a new event only after recovery past the hysteresis.
- **VESC traction.** A bench test with the wheels off the ground: commanded wheel speed against the VESC's measured speed. It replaces the ESC tick calibration (`test_speed_calibration.py`).
- **Milestone 3 policies, as pure-function tests** like the Velocity mux's: Mode priority and pre-emption (Low battery during Exploration or a strong-wifi Return goes Home; Link loss during a Home Return keeps going Home; teleop overrides all), frontier detection and area clipping on fixture grids, blacklisting after Stuck, done when none left, link up/down decisions and stale-teleop dropping, and choosing the strong-wifi pose to Return to.
- **Milestone 3 on the car:** explore a room and the patio to `done`. Walk out of range mid-Exploration: the car holds, then Returns to strong wifi. Lower the Low battery threshold above the pack's voltage: the car stops exploring and drives Home.
- **Milestone 4 policies, as pure-function tests:** the Localization states (localizing → localized or failed → fresh map), Goals and Modes refused while localizing, and the order of prior poses (Home, then tapped, then global). Automatic save: done → saved, and every other end → not saved. A loaded map is updated, a fresh one gets a new name, and the backup is kept. A save → load round trip of a Saved map directory gives back the same Home, strong-wifi poses, seen record and area.
- **Milestone 4 on the car:** explore a room to done and check it saved itself, then power off. Start at Home, load: localized within a timeout, then drive to a Goal clicked in the loaded map. Start somewhere else and tap a rough pose: localized. Load the wrong room's map: failed, and the car runs on a fresh map. Repeat on the patio and on grass.
- **Launch tests** for the new bring-up, like `test_l2_test_launch.py`: frames, parameters and the unbuilt-package fallback.
- **Acceptance run.** #1's criterion: five Goals in a row on the patio and five indoors, 3–10 m away, at least one obstacle in the path, no intervention, at most one Recovery per Goal. Add five on grass with a slope or a curb.

## Out of Scope

- Resolving a Target from language or an image. The camera's colour stream is kept partly for this, but the VLM step isn't touched.
- Reversing as part of a planned path (#21, #23). The L2's view behind the car will matter for rear safety (#22, archived with v2) when reversing comes back.
- Moving obstacles beyond stopping when blocked.
- A live Colorized cloud, if offline turns out to be enough.
- Acting on Low battery in milestones 1 and 2: there it is only an event. Milestone 3 adds the Return Home.
- Docking or charging at Home. The car stops there.
- Saving the explored map in milestone 3. Automatic save on done arrives with milestone 4.
- Merging two Saved maps of the same place, editing a Saved map, and maps with several floors.
- Localizing while driving, or switching maps mid-run.
- Fusing the VESC's wheel speed into odometry.

## Further Notes

- **Mount, open until it arrives:** height and tilt decide the blind zone around the car. The L2's field of view is a hemisphere (360° × 90°), so a level mount on top sees little of the ground close to the car, and a tilt trades sky for ground. Pick the tilt so the ground about one car length out is in view.
- **The power-cycle rule from #50 applies:** any `work_mode` change takes effect only after a power cycle.
- **Ethernet link:** the L2 needs its own 12 V supply and the `enP8p1s0` link. The watchdog should report a missing link clearly rather than only "stale".
- **Load:** elevation mapping on the GPU and LIO on the CPU replace visual SLAM and nvblox, so the Jetson budget should be similar or lower. Measure it, as #40 did for foxglove_bridge.
- **VESC, open:** model, USB or CAN, motor and gear ratio, and whether the steering servo should move to the VESC's servo output and free the PCA9685. ESC-era values (the tick calibration, the coast at neutral) stop applying, and braking becomes a VESC setting.
- **Milestone 3 decisions still open, carried over from #42 and #43:** frontier choice (nearest vs size vs a mix), which signal defines Link loss, the hold and Return timeouts, and the strong-wifi signal threshold. #42 and #43 are archived with v2; milestone 3's issues will be filed fresh from this spec.
- **Localization outdoors:** lidar localization matches geometry, not appearance, so it should handle changing light better than #34's visual SLAM plan would have. Grass that has grown, moved furniture and parked cars still change the geometry. Measure success rate and time on the patio and grass before relying on it, as #34 proposed.
- **#34 (archived with v2) is answered by milestone 4 and ADR-0002.**
- **Glossary:** CONTEXT.md gains Correction, Traversability, Colorized cloud, Low battery, Mode, Exploration, Home, Return, Link loss, Saved map and Localization. The definitions of Perception bring-up, Perception watchdog and Hardware interface change when this lands.
