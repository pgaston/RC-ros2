# RCCar packages

Two ROS 2 Humble packages that make a hobby RC car drivable from ros2_control.

- **pca9685_hardware_interface**: the Hardware interface. A ros2_control system plugin that turns a Steering joint angle and a Traction joint wheel speed into servo and ESC pulses on a PCA9685 over I²C. It is based on rosblox's PCA9685 ros2_control hardware interface on GitHub, reworked for one servo and one ESC with no feedback.
- **rc_hardware_control**: the car itself. URDF, Steering controller configuration, Nav2 parameters, the full-stack launch, and a few helper scripts.

The vocabulary (Traction joint, Steering joint, Steering controller, Hardware interface, Goal relay, Perception bring-up, Vehicle geometry) is defined in `CONTEXT.md` at the repo root.

## Layout

```
pca9685_hardware_interface/
  include/, src/        plugin, I²C adapter, pure mapping code
  test/                 gtests for the servo and traction mapping (no I²C needed)
  TestPCA9685ESC.py     Adafruit bench scripts for calibrating the ESC and servo
  TestPCA9685ServoESC.py  without ROS; the numbers they find go into the URDF
rc_hardware_control/
  description/description.urdf.xacro   vehicle geometry and the ros2_control block
  config/steer_bot_hardware.yaml       controller manager and the Steering controller
  config/velocity_mux.yaml             velocity mux sources, priorities, timeouts
  config/my_custom_nav2_params.yaml    Nav2
  config/disable_shm.xml               FastDDS profile used inside the container
  behavior_trees/navigate_to_pose_car_like.xml   Recovery: reverse, pause, replan; three then abort
  launch/rccarauto.launch.py           the full stack
  launch/perception.launch.py          Perception bring-up: the L2 driver, l2_imu_leveler.py, Point-LIO, lio_odometry.py
  launch/sensors.launch.py             everything but motor control: watchdog, camera, Vizanti, Nav2 on request
  launch/camera_depth_test.launch.py   depth from the camera alone, scored against the L2; in no other launch
  test/test_perception_launch.py       the Perception bring-up interface, under colcon test
  test/test_vehicle_geometry.py        every value derived from the xacro's Vehicle geometry
  test/test_behavior_tree.py           the car-like tree's shape and limits
  scripts/                             see below
```

## Hardware interface

The ros2_control block in the URDF is the plugin's whole interface. Every parameter there is read and the plugin warns about any it does not recognise. The ESC calibration (offsets, output cap, dead-band, pulse widths, arming and direction-change dwells) lives only there.

- `steering_joint`: position command in radians. 0 maps to `neutral_pulse_us`; `min_angle` and `max_angle` map to `min_pulse_us` and `max_pulse_us`.
- `traction_joint`: velocity command in rear-wheel rad/s from the Steering controller. `max_wheel_speed_rad_s` maps that linearly onto the ESC output band between `forward_offset` and `max_output`; reverse has its own line (`max_reverse_wheel_speed_rad_s`, `reverse_offset`, `reverse_max_output`). A command above the dead-band but below `min_wheel_speed_rad_s` drives at that speed.

There is no feedback. The state interfaces echo the command and `steer_bot_hardware.yaml` sets `open_loop: true`.

## Vehicle geometry and the costmaps

The measured dimensions live once, as xacro properties at the top of the URDF. The Steering controller's wheelbase and wheel radii, the Nav2 footprint (chassis box plus 2 cm), the planner's minimum turning radius floor and the Arrival tolerance (one car length) are derived from them, the L2 mount is fixed to base_link, the obstacle band's lower edge is the tallest climbable step, and `test_vehicle_geometry.py` fails if any copy drifts.

Both costmaps read one obstacle source, the L2 cloud on `/unilidar/cloud` through an obstacle layer, plus inflation. Interim until Traversability (#58, #62): any point between 0.0295 m (`max_step_height` in `vehicle_geometry.py`, half the wheel radius) and 0.65 m (above the mast) above odom's z = 0 marks a cell, and every ray clears. odom's z is zero at the floor under the car where the odometry started, so the band is a height above the floor on level ground and tilts with odom on a slope. Nav2 reads odometry on `/odom` (lio_odometry.py from Point-LIO). The costmaps are in odom; Goals are held in map (ADR-0002), and map -> odom is an identity until loop closure (#56).

## Build and run

Inside the Isaac ROS container:

```bash
colcon build --packages-select pca9685_hardware_interface rc_hardware_control --symlink-install
source install/setup.bash
ros2 launch rc_hardware_control rccarauto.launch.py
```

Without motor control (no PCA9685 or VESC), `sensors.launch.py` runs everything else: the Perception watchdog with the L2 bring-up, the colour camera, Vizanti, and with `nav:=true` Nav2 and the Goal relay. The Perception bring-up's arguments are `transport` (ethernet), `lidar_ip`, `local_ip`, `serial_port`, `range_max` and `lio` (true). Point-LIO is built from source: `scripts/fetch_point_lio.sh`.

## Planning, Arrival, Stuck and Recovery

The planner is Smac Hybrid with the DUBIN motion model, so every plan is forward only. Arrival is being within one car length of the Goal with heading ignored; the tolerance latches once met. The car is Stuck when it has not moved 10 cm in 15 s. Path-following failure, Stuck included, runs a Recovery from `behavior_trees/navigate_to_pose_car_like.xml`: settle for a second, reverse at 0.6 m/s for 5 cm, which with the ESC coast (#28) is about 30 cm, pause two seconds, and carry on with the plan the tree has been recomputing at 1 Hz all along. Three Recoveries, then the Goal aborts. Planning failure aborts at once, so a Goal in a wall never moves the car. There is no spin, no drive-on-heading and no assisted teleop. `rccarauto.launch.py` rewrites the Nav2 params file so the behaviour tree parameter points at the installed tree.

## Velocity mux and teleop

The Steering controller (`bicycle_steering_controller`) listens only to `/cmd_vel_mux`, the velocity mux's TwistStamped output. The mux has two sources, teleop on `/cmd_vel_teleop` and Nav2 on `/cmd_vel`, and teleop always wins. A source that goes quiet for longer than its timeout drops out (teleop 1.0 s, Nav2 0.5 s), so releasing teleop hands the car back to Nav2 if a Goal is active, and if nothing is fresh the mux publishes zero and the car stops. The values and the reasoning are in `config/velocity_mux.yaml`.

Teleop is the Foxglove Teleop panel publishing `geometry_msgs/Twist` on `/cmd_vel_teleop`; its 5 Hz default works, 10 Hz tolerates more Wi-Fi loss. Over ssh, the keyboard fallback is:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop \
  -p speed:=0.6
```

Teleop sends real m/s, and the hardware plugin turns that into ESC throttle with the traction calibration in `description/description.urdf.xacro` (#27). Below 0.097 m/s the ESC is held neutral, from there to 0.46 m/s the car drives at 0.46 m/s, the slowest it can, and one PCA9685 step is about 0.13 m/s. The keyboard's `speed:=0.6` and the Foxglove layout `scripts/isaac_ros.json` (0.6 m/s forward, 0.7 m/s reverse) send the same forward pulse as Nav2's cap. `test_speed_calibration.py` ties the calibration, Nav2, the Recovery and the Perception watchdog together.

To drive the car from a script on the bench, publish to the teleop topic so the mux passes it through:

```bash
ros2 run rc_hardware_control test_bicycle.py     # scripted forward, turns, reverse, stop
```

## Stopping a Goal, and watching the plan

Teleop only pauses a Goal: while it is held the mux ignores Nav2, and once it is released Nav2 drives on. To end the Goal, call `/goal_relay/stop` (`std_srvs/Trigger`). The Goal relay cancels every `navigate_to_pose` Goal, including ones sent around it, reports `aborted: cancelled by the operator` on `/goal_relay/status`, and answers with what it did. In Foxglove, a Call Service panel on `/goal_relay/stop` with request `{}` is the stop button; the bridge supplies the request type. Any `std_msgs/String` on `/goal_relay/cancel` does the same, for scripts; a Foxglove Publish panel on that topic did not work on the car (2026-09-17), and `std_msgs/Empty` cannot be used there because foxglove_bridge 3.2.4 never publishes it. Without Foxglove:

```bash
ros2 service call /goal_relay/stop std_srvs/srv/Trigger
ros2 topic pub --once /goal_relay/cancel std_msgs/msg/String "{data: stop}"
```

To watch the plan in Foxglove, use a 3D panel with display frame `odom` and turn on `/global_costmap/costmap` and `/local_costmap/costmap` (colour mode Costmap, partly transparent), then `/plan` (`nav_msgs/Path`, replanned at 1 Hz) and `/goal_pose` above them. Leave `/unilidar/cloud` off over Wi-Fi.

Tests run without hardware: gtests for the mapping code, pytest for the perception launch interface.

```bash
colcon test --packages-select pca9685_hardware_interface rc_hardware_control
```

## Scripts

| Script | Purpose |
| --- | --- |
| `test_bicycle.py` | Publishes a fixed sequence of Twist commands on `/cmd_vel_teleop` to exercise steering and traction. |
| `cmd_vel_logger.py` | Prints every `/cmd_vel` message, for watching what Nav2 sends. Remap it to watch another topic. |
| `velocity_mux.py` | The velocity mux: Twist in from teleop and Nav2, TwistStamped out. Started by the launch with `config/velocity_mux.yaml`. |
| `goal_pose_relay.py` | The Goal relay. Forwards `/goal_pose` and `/clicked_point` to Nav2's NavigateToPose action; `/goal_relay/stop` stops it. |
| `rs-imu-calibration.py` | Intel's RealSense IMU calibration tool, kept for bench use. Not a ROS node. |

## Troubleshooting

```bash
sudo chmod 666 /dev/i2c-*          # I²C permission inside the container
ros2 control list_controllers      # bicycle_steering_controller (the Steering controller) should be active
ros2 topic echo /joint_states      # echoes the commanded angle and speed
```

The PCA9685 is expected at address 64 (0x40) on `/dev/i2c-7`; both are parameters in the URDF hardware block.
