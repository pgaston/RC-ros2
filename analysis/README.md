# Bag analysis on the desktop

A catalog of the bags, 3D clouds from them, and image and depth pairs to fine-tune a
depth-from-one-camera model. It runs in this repo's Docker setup on an x86_64 PC and takes the
sensor mounts from the URDF, the IMU leveling from `rc_hardware_control`, and Point-LIO's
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
    analysis/lab rig 20261228-0843 05349cd # which commit's URDF has the mounts as they were
    analysis/lab odom 20261228-0843        # the car's path; any part of the name that matches one bag
    analysis/lab map 20261228-0843         # the 3D cloud
    analysis/lab view 20261228-0843 --save /data/view.rrd
    analysis/lab list

**The rig** is a git commit, tag or branch. It is often later than the recording, because mounts get
measured afterwards: name the commit where the URDF matches how the car was, not the one it ran.
Tagging each mount change (`git tag rig-20261228 05349cd`) makes them easy to name. `none` is for
bags not made on the car. The /tf_static in a bag is not used. Commits whose URDFs place the L2 and
camera alike share a rig id, so other changes to the car do not ask for a new calibration.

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
2. On the PC, outside the container (no `-d` flag to preprocess: the car is parked):

       xhost +local:root; mkdir -p ~/rccar-bags/calibration/work
       docker run --rm -it --net host --gpus all -e DISPLAY=$DISPLAY \
         -v ~/rccar-bags/l2/calibration:/bags -v ~/rccar-bags/calibration/work:/work \
         koide3/direct_visual_lidar_calibration:humble bash
       ros2 run direct_visual_lidar_calibration preprocess -a -v /bags /work
       ros2 run direct_visual_lidar_calibration initial_guess_manual /work   # pick matching points, Save
       ros2 run direct_visual_lidar_calibration calibrate /work

3. `analysis/lab calib-import 05349cd /data/calibration/work/calib.json`, and compare the camera
   position it prints with the car. `lab calib-guess REF` takes it from the URDF, for a first look only.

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

## On the car

    analysis/lab export --name first            # a trained model, to /data/exports/first
    analysis/lab export --name stock --base     # the same model as downloaded: what training has to beat

Each prints the command that copies it to the car. Copy the calibration, `/data/calibration/rig-*.json`,
to the same `depth_models` folder. Then `camera_depth_test.launch.py` (main README) runs the model there and
scores it against the L2 on a live drive. Run `stock` and `first` over the same route to compare them.

- `error` is the mean distance from the L2, `reads` the typical bias (+ is too far), `too far` the share of
  points more than 25% beyond the L2: for driving, the number to watch, on the `obstacles` line most.
- The L2 is the yardstick, not the truth: camera calibration, odometry and clock errors all count
  against the camera, most at edges.
- `--camera 1280x800` with `--base` when the camera is not 640x480; a trained model has its camera's shape.
