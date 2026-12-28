# Bag analysis on the desktop

A catalog of the bags, 3D clouds from them, and image and depth pairs to fine-tune a
depth-from-one-camera model. It runs in this repo's Docker setup on an x86_64 PC and takes the
sensor mounts from the URDF, the IMU leveling and the L2's range correction from `rc_hardware_control`, and Point-LIO's
settings from `perception.launch.py`, so it processes a bag as the car would.

## Start

On the desktop (Ubuntu, NVIDIA card with its driver, Docker, nvidia-container-toolkit, git-lfs):

    git clone https://github.com/pgaston/RC-ros2 && cd RC-ros2
    git checkout v3/desktop-analysis
    ./start_desktop.sh             # says what is missing; the first image build is long
    # then, in the container:
    analysis/build.sh              # the car's packages and Point-LIO
    analysis/test.sh               # two simulated drives with known answers, about 3 minutes

Bags and everything made from them live in `~/rccar-bags` on the PC (`RCCAR_DATA=/big/disk
./start_desktop.sh` for elsewhere), `/data` in the container. Allow 60 GB for the image.

`start_workspace.sh`, `Dockerfile.rccarauto` and the Jetson's docker arguments are unchanged.

## Every session

    analysis/lab sync                      # copy new bags (set analysis/lab.yaml first), catalog them
    analysis/lab rig 20261228-0843 05349cd # only for bags recorded without their URDF
    analysis/lab odom 20261228-0843        # the car's path; any part of the name that matches one bag
    analysis/lab map 20261228-0843         # the 3D cloud
    analysis/lab view 20261228-0843 --save /data/view.rrd
    analysis/lab list

**Every bag carries its URDF.** The car's recorder writes `recorded.urdf` into each bag's folder (the
Jetson needs this branch's `session_bag.py`), and the lab uses it. So the mounts and camera can change
without touching what older bags say. The /tf_static in a bag is not used.

`lab rig BAG REF` uses the URDF of another commit, branch or tag instead: for bags from before the
recorder did this, and for mounts measured after the recording. It is copied to `robot.urdf`, the one in
use, beside the bag. `lab rig BAG recorded` goes back; `none` is for bags not made on the car.

When the L2, the camera or their mounts change:

1. Measure, edit `description.urdf.xacro` and commit, all before recording.
2. For a new camera, also change the name in `<visual name="D435">` under `camera_link`.
3. Record a calibration bag (below). Bags with the same camera and mounts share a rig id in `lab list`;
   a new id has no calibration until it is given one.

A camera other than the RealSense must publish the same topics (`/camera/color/image_raw/compressed`,
`/camera/color/camera_info`) and needs its lens calibrated first (ROS `camera_calibration`, a checkerboard).

**Bags hold the L2's distances as it gave them, about 10% too far.** The lab corrects them as the car does
(`l2_range.py`). Anything else that opens a bag, Foxglove included, shows them uncorrected.

`lab odom` needs the car parked on level floor for 3 s near the start of the bag: that is how it
measures the L2 IMU's error for that power-up. It stops at a lidar gap or a jump and says so.

Fill in the rest of `notes.yaml` beside each bag. `/data/lab.db` is SQLite, rebuilt from the files
each time: `lab browse`, or `lab sql "SELECT ..."`. Back up `l2/` and `calibration/`; the rest can be
made again. `stale` in `lab list` means the mounts, calibration or odometry changed since.

The viewer has a window of its own: on the PC, `pip install rerun-sdk` in a virtual environment, then
`rerun ~/rccar-bags/view.rrd`. The `.ply` clouds also open in CloudCompare, and bags in Foxglove.

## Calibrate the camera

Needed for colour and depth labels, again whenever the ball head moves.

1. Park facing a cluttered scene at 1-5 m and record 30 s of raw colour, 3-5 scenes, then `lab sync`:
   `ros2 launch rc_hardware_control l2_record.launch.py raw_color:=true output_dir:=~/.ros/bags/l2/calibration`
2. `analysis/lab calib-bags` copies them to `calibration/corrected_bags` with the L2's range corrected: the
   tool below reads bags directly, and from the originals the camera would come out about 10% too far from
   the L2. It takes every bag in `l2/calibration` with the newest one's rig, or the bags you name, and
   replaces the copies made before.
3. On the PC, outside the container (no `-d` flag to preprocess: the car is parked):

       xhost +local:root; mkdir -p ~/rccar-bags/calibration/work
       docker run --rm -it --net host --gpus all -e DISPLAY=$DISPLAY \
         -v ~/rccar-bags/calibration/corrected_bags:/bags -v ~/rccar-bags/calibration/work:/work \
         koide3/direct_visual_lidar_calibration:humble bash
       ros2 run direct_visual_lidar_calibration preprocess -a -v /bags /work
       ros2 run direct_visual_lidar_calibration initial_guess_manual /work   # pick matching points, Save
       ros2 run direct_visual_lidar_calibration calibrate /work

4. `analysis/lab calib-import CALIBRATION_BAG /data/calibration/work/calib.json`, and compare the camera
   position it prints with the car. `lab calib-guess BAG` takes it from the URDF, for a first look only.

## Depth training

    analysis/lab pairs BAG BAG ...         # then look through /data/derived/<bag>/pairs/overlay
    analysis/lab train --name first --train BAG BAG --val OTHER_BAG
    analysis/lab predict OTHER_BAG --name first

Pairs are a .jpg and a 16-bit .png (millimetres along the camera's axis, 0 = not measured).

- `--val` is whole bags, best from another place. Frames of one drive are near copies.
- The L2 sees little above its own height, so the upper part of most pictures has no labels, and
  neither training nor the scores say anything about depth there.
- Things that move are smeared over the `--window`. Record without people walking about.
- Another camera needs its own intrinsics, and pictures from it in the training set.
