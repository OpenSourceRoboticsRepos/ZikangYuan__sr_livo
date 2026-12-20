# CLAUDE.md

## What this is

SR-LIVO (RA-L 2024, Yuan et al.): LiDAR-inertial-visual odometry and mapping built on the R3LIVE
framework. Its key idea is **sweep reconstruction**: the raw LiDAR stream is re-segmented so that
each reconstructed sweep ends exactly at an image timestamp. The LIO module (an ESIKF with
CT-ICP-style point-to-plane residuals on a voxel map) therefore estimates the state at every image
time, and the VIO module (a second ESIKF, photometric/optical-flow residuals against the RGB map)
only refines camera parameters and colors the map.

## Build

ROS 1 catkin package `sr_livo` (C++14). Tested upstream on Ubuntu 20.04 / Noetic, PCL 1.10,
OpenCV 4.2, Ceres 1.14, Eigen 3.3. Needs `livox_ros_driver` (only for `CustomMsg`).
`thirdLibrary/tessil-src` (robin_map) is pulled in with CMake FetchContent from the local folder.

```bash
catkin_make   # in a workspace with sr_livo and livox_ros_driver in src/
```

## Run

```bash
roslaunch sr_livo livo_ntu.launch            # NTU-VIRAL (Ouster OS1-16 + VN100 + left camera)
roslaunch sr_livo livo_r3live.launch         # R3LIVE dataset, sensor_msgs/Image
roslaunch sr_livo livo_r3live_compressed.launch
rosbag play SEQUENCE.bag --clock
```

Outputs go to `output_path` (default `$(find sr_livo)/output`, must exist): `pose.txt`
(TUM: `t x y z qx qy qz qw`, IMU frame, one line per reconstructed sweep), `velocity.txt`,
`bias.txt`, `parameter_list.txt` and, on shutdown, `rgb_map.pcd` (colored map).
Topics: `/Odometry_after_opt`, `/path`, `/cloud_registered_current`, `/color_global_map`.

## Architecture

- `src/lioOptimization.cpp` - node `main`, ROS callbacks, sweep reconstruction (`cloudProcessing`
  buffers + image-time cutting), LIO state update, pose output, RGB map export.
- `src/cloudProcessing.cpp` - per-LiDAR-type preprocessing (Livox / Velodyne / Ouster), point timing.
- `src/eskfEstimator.cpp`, `src/state.cpp` - ESIKF for IMU propagation and LIO update.
- `src/cloudMap.cpp` - voxel hash map (tsl::robin_map).
- `src/imageProcessing.cpp`, `src/rgbMapTracker.cpp`, `src/opticalFlowTracker.cpp`,
  `src/lkpyramid.cpp` - VIO: LK tracking against the RGB map, camera ESIKF, map coloring.
- `config/*.yaml` - sensors, extrinsics, intrinsics, map/ICP options per dataset.

## Docker (replication)

- `Dockerfile` - `ros:noetic-ros-base-focal`, apt PCL/OpenCV/Ceres, message-only
  `docker/livox_ros_driver`, `catkin_make -j3`, runs as non-root user `demo`.
- `docker/run_demo.sh` (default CMD) - roscore on a private port, `docker/livo_ntu_headless.launch`
  (no rviz, `output_path` argument), plays NTU-VIRAL `eee_03` in real time (1x), then compares `pose.txt` with
  the Leica ground truth (`docker/extract_gt.py`, `docker/eval_ate.py`: SE(3) Umeyama and SE(3) +
  prism lever arm) and prints `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_ntu_viral.sh` - downloads a sequence from the Hugging Face NTU-VIRAL mirror.

```bash
docker build --progress=plain -t osrr/zikangyuan__sr_livo:demo .
mkdir -p ntu && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --user $(id -u):$(id -g) -v $PWD/ntu:/data \
    osrr/zikangyuan__sr_livo:demo /catkin_ws/src/sr_livo/docker/fetch_ntu_viral.sh /data eee_03
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --user $(id -u):$(id -g) -v $PWD/ntu:/data \
    osrr/zikangyuan__sr_livo:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/zikangyuan__sr_livo:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/zikangyuan__sr_livo:demo osrr/zikangyuan__sr_livo:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
