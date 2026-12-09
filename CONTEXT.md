# RC Car

An autonomous RC car on a Jetson that maps its surroundings, indoors and on patio or grass, with a depth camera and drives itself to a target chosen from a natural-language instruction.

## Language

### Vehicle

**Traction joint**:
The ESC-driven joint that moves the car forward or backward. Commanded by velocity.
_Avoid_: Tracking joint, drive joint, throttle

**Steering joint**:
The servo-driven joint that sets the front-wheel angle. Commanded by position.
_Avoid_: Turn joint

**Low battery**:
The state of the drive battery's voltage, as the VESC measures it, being below a configured threshold. Announced as an event, which starts a Return Home.
_Avoid_: Battery alarm, flat battery, undervoltage

### Navigation

**Goal**:
The pose the car is currently driving to. Only position matters; heading is ignored.
_Avoid_: Target, waypoint, destination, goal pose

**Target**:
A thing in the world, identified from a natural-language instruction, that resolves to a Goal.
_Avoid_: Goal, object, landmark

**Arrival**:
The state of being within roughly one car length of the Goal, regardless of heading.
_Avoid_: Reached, success, done

**Stuck**:
The state of making no progress toward the Goal for a bounded time.
_Avoid_: Blocked, failed, oscillating

**Recovery**:
A short straight reverse taken when Stuck. The only situation in which the car reverses.
_Avoid_: Backup, escape, retry

**Correction**:
A shift of the map frame relative to odom when loop closure recognizes a place already mapped. Expected and usually small; distinct from an odometry failure, which is a jump in odom itself.
_Avoid_: Pose jump, relocalization, glitch

### Autonomy

**Mode**:
What the car is doing on its own at a given moment: idle, an operator Goal, Exploration, or a Return. One at a time; a higher-priority Mode cancels a lower one. Teleop is not a Mode: it overrides all of them.
_Avoid_: State, task, mission, behaviour

**Exploration**:
The Mode in which the car picks its own Goals at the edge of what it has seen inside an operator-drawn area, until nothing in the area is left unseen.
_Avoid_: Survey, mapping run, frontier mode

**Home**:
The pose the car Returns to on Low battery: where the run started, unless the operator sets another or a loaded Saved map brings its own.
_Avoid_: Base, dock, origin, start

**Return**:
The Mode in which the car drives itself back to a known pose: Home on Low battery, or the last spot with strong wifi on Link loss. The car waits where it ends.
_Avoid_: Recovery (the short reverse when Stuck), return-to-home, RTH, retreat

**Link loss**:
The state of the operator's link to the car being down for longer than its timeout. Holds the car, then starts a Return to strong wifi.
_Avoid_: Disconnect, wifi drop, comms loss

### Maps

**Saved map**:
A map of a place kept between runs under a name, together with its Home, its strong-wifi spots and what Exploration has seen there. Saved by the operator, or automatically when an Exploration finishes as done.
_Avoid_: Site, map file, saved session

**Localization**:
Finding where the car is in a loaded Saved map, at the start of a run. It either succeeds, and the car carries on in that map, or fails, and the car carries on in a fresh one.
_Avoid_: Relocalization, alignment, auto-alignment

### Perception

**Traversability**:
How passable a patch of ground is for this car, judged from its height, slope, step and roughness in the elevation map. What the costmap is built from.
_Avoid_: Obstacle band, occupancy, cost

**Colorized cloud**:
L2 points coloured from the camera's images, for viewing only; nothing drives on it. May be produced offline from a recording.
_Avoid_: RGB cloud, fused map, textured map

### Control layers

**Path follower**:
The Nav2 plugin that turns a planned path into a velocity command, honouring the car's minimum turning radius.
_Avoid_: Controller, local planner, Ackermann controller

**Steering controller**:
The ros2_control module that turns a velocity command into a steering angle and a traction speed using the bicycle model.
_Avoid_: Controller, bicycle controller, Ackermann controller

**Car-like**:
Motion with a minimum turning radius and no turning in place. The kinematic constraint both control layers must respect.
_Avoid_: Ackermann, bicycle, non-holonomic

### Modules

**Goal relay**:
The only NavigateToPose client. Owns Goal admission, preemption, and outcome, and publishes accepted, rejected, arrived, stuck, and aborted on a status topic. A Goal asked for through its service is also answered to the caller: accepted, or why not. Admits a Goal only when the robot pose, an occupancy grid, and a healthy Perception watchdog status are all present. Anything that wants the car to go somewhere, including a future VLM brain, calls it.
_Avoid_: Goal server, nav client, brain

**Perception bring-up**:
The launch module that starts the L2 driver, the lidar-inertial odometry (Point-LIO) and the relay that turns it into odom -> base_footprint, together; any of them exiting ends all of them. Its interface is the L2 transport and addresses, and whether to run the odometry. Run by the Perception watchdog in the full launch and in the launch without motor control. The camera is not part of it: in v3 it is for people, not perception.
_Avoid_: Sensor stack, camera launch

**Vehicle geometry**:
The measured dimensions in the URDF xacro properties, the single source for every derived value: controller wheel radius and wheelbase, costmap footprint, minimum turning radius floor, Arrival tolerance, the L2 mount, and the obstacle band lower edge (the tallest step the car climbs). A test asserts the derived values match.
_Avoid_: Robot params, dimensions config

**Velocity mux**:
The only publisher the Steering controller listens to. Merges the teleop source, the Perception watchdog's hold, and Nav2's command by priority: teleop always wins, the hold outranks Nav2, a source that goes silent for longer than its timeout drops out, and with nothing fresh it publishes zero so the car stops. Its interface is the source topics, priorities and timeouts in its configuration.
_Avoid_: Twist mux, cmd_vel mux, arbiter, deadman node

**Perception watchdog**:
The owner of the Perception bring-up. Runs it as a child process, holds the car through the Velocity mux while the L2 cloud, the L2 IMU or the odometry is stale, and when a stream stalls or the bring-up exits it cancels the Goal and restarts the bring-up. A missing Ethernet link to the L2 holds the car and says so, without restarting anything until the link is back. Also judges the odometry in odom: a jump cancels the Goal and restarts the bring-up, while a Correction is never a failure; Nav2 driving without the pose moving cancels the Goal and latches the hold until an operator resets it. Publishes starting, healthy, stale, latched, restarting, and down on a status topic.
_Avoid_: Camera watchdog, supervisor, heartbeat, perception monitor

**Hardware interface**:
The ros2_control plugin that turns a Steering joint angle and a Traction joint wheel speed into servo and ESC pulses. Its interface is the ros2_control block in the URDF; every parameter there is read and nothing else configures it. It has no feedback; the Steering controller runs open loop.
_Avoid_: Motor driver, PCA9685 node, ESC controller
