---
status: accepted
---

# Navigate in the map frame, with lidar loop closure

Supersedes ADR-0001. In v3 the Unitree L2 replaces the camera for perception, and its lidar-inertial odometry drifts by centimetres where visual SLAM drifted by decimetres. Visual SLAM's pose jumps from lost tracking were the main cause of the mid-drive wandering ADR-0001 avoided, and v3 does not have them. A loop-closure Correction does still happen, but with lidar it is small. Goals, the global plan and the global costmap now live in map, so a Goal holds to the physical spot through a long drive, and maps can later persist between runs (#34). The local costmap and the elevation map stay in odom as rolling windows, so a Correction never smears obstacles under the car.

## Consequences

- A Correction shifts the global path under the car. The behaviour tree replans every second from the corrected pose, and the Path follower re-transforms the path into the car's frame every cycle, so a Correction bends the approach for at most a second. Nothing triggers an extra replan: forcing one immediately would save under a second and would need Nav2 to abort and resend the Goal (decided on #61).
- The Perception watchdog has to tell the two kinds of jump apart. A jump in odom is an odometry failure and gets the v2 treatment (cancel the Goal, restart the bring-up). A jump in map → odom is a Correction and does not.
- When the VLM step resolves a Target to a Goal, it does so in map, and the Goal stays valid as long as the map does.
- Maps can persist between runs: a Saved map is loaded and the car localizes in it (v3 spec, milestone 4; #34). That makes the chosen loop-closure back end harder to swap, because Saved maps are in its format.
