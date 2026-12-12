# CLAUDE.md

## What this is

`multi_sensor_calibration` (TU Delft Intelligent Vehicles) is the extrinsic calibration tool of
Domhof, Kooij and Gavrila, "An Extrinsic Calibration Tool for Radar, Camera and Lidar", ICRA 2019.
A calibration board with four circular holes and a trihedral corner reflector behind it is detected
by every sensor (lidar: 4 circle centres, stereo/mono camera: 4 circle centres, radar: 1 reflector
point); the detections of many board locations are accumulated and a joint optimizer estimates all
sensor poses. Three optimization configurations from the paper are implemented:
PSE (pose and structure estimation, calibration mode 0/1), MCPE (minimally connected pose
estimation, mode 2) and FCPE (fully connected pose estimation, mode 3, default).

ROS 1 catkin workspace packages (C++ unless noted):

- `common`: robust least squares helper library.
- `lidar_detector`: board detection in a point cloud (PCL). `lidar_detector_cli <in.pcd> <config.yaml> <out.yaml|pcd>`
  works without a ROS master; `lidar_detector_node` is the ROS wrapper.
- `mono_detector`: circle detection (OpenCV) + solvePnP. `mono_detector_cli <img> <image_processing.yaml> <intrinsics.ini> <object_points.yaml> <out.yaml|pcd>`.
- `stereo_detector`: board detection in a stereo point cloud.
- `radar_detector`: picks the reflector from an astuff `radar_msgs/RadarDetectionArray`.
- `accumulator`: collects detections per board location; services `~load`, `~save`,
  `~toggle_accumulate`, `~optimize` (forwards to `/optimizer/optimize`), `~remove`.
- `optimization` (Python 3): `src/main.py` (CSV/YAML command line), `src/server.py` (ROS service
  `/optimizer/optimize`), `src/optimization/{PSE,MCPE,FCPE,iterative_covariance_estimation}.py`.
  Writes `<sensor>.yaml` (transform) and `<sensor>.launch` (static_transform_publisher) to `results/`.
- `urdf_calibration`: writes calibrated poses into a URDF.
- `multi_sensor_calibration_launch`: launch files, rviz config, Prius scripts.

Bundled data: `lidar_detector/example/lidar.pcd`, `mono_detector/data/example_image{1,2}.png`,
`optimization/data/example_data/*.csv` (29 board locations, lidar/camera/radar, plus versions with
injected errors and an ignore file), `accumulator/data/example_data.yaml` (ROS example).

## Build

ROS Melodic (Ubuntu 18.04) or Kinetic; Python 3 for the optimizer (needs numpy, scipy, sklearn,
matplotlib, yaml, rmsd, rospkg, tikzplotlib).

```
mkdir -p ws/src && ln -s $PWD ws/src/ && cd ws && catkin_make && source devel/setup.bash
```

## Run

```
cd optimization
python3 src/main.py --lidar data/example_data/lidar.csv --camera data/example_data/camera.csv \
    --radar data/example_data/radar.csv --calibration-mode 3 --visualise
# ROS: roscore; rosrun accumulator accumulator; rosrun optimization server.py
rosservice call /accumulator/load "data: {data: '<repo>/accumulator/data/example_data.yaml'}"
rosservice call /accumulator/optimize
```

## Docker (replication files, not upstream)

- `Dockerfile`: `ros:melodic-perception-bionic`, refreshes the expired ROS apt key, installs the
  ROS/Python deps (rmsd 1.4, tikzplotlib 0.9.8, rospkg/catkin_pkg for rospy under Python 3),
  builds the catkin workspace in `/catkin_ws`. Default command: `docker/run_demo.sh`.
- `docker/run_demo.sh`: headless demo, CPU only, ~1 min. Lidar detector on the bundled pcd, mono
  detector on the two bundled images (both checked for a 0.24 m square of circle centres),
  optimizer in FCPE/MCPE/PSE and the README examples (RMSEs compared with the README values),
  and the full ROS pipeline (roscore + accumulator + optimizer server on `example_data.yaml`).
  Prints `[demo] RESULT: PASS|FAIL`; logs, figures and result YAML/launch files go to `/out`.
- `docker/run_main.py`: runs `src/main.py` with an Agg backend, saving the figures instead of showing them.
- `docker/check_rmse.py`, `docker/check_board.py`: result checks.

```
docker build --progress=plain -t osrr/tudelft-iv__multi_sensor_calibration:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -v $PWD/out:/out osrr/tudelft-iv__multi_sensor_calibration:demo
```

Known data quirk: `accumulator/data/example_data.yaml` stores the radar RCS in the `z` field (format of
an older radar detector), while the current `server.py` treats non-zero radar `z` as a 3D radar
position. Loaded as shipped, the radar RMSE is ~1.58 m; with radar `z` set to 0 (what the current
`radar_detector` publishes for a 2D radar) the README values (0.0146 / 0.0239 / 0.0221) are reproduced.
The demo runs both and gates PASS on the second.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/tudelft-iv__multi_sensor_calibration:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/tudelft-iv__multi_sensor_calibration:demo osrr/tudelft-iv__multi_sensor_calibration:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
