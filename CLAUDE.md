# CLAUDE.md

## What this is

VI-MEAN (Yang, Gao, Shen, "Real-time Monocular Dense Mapping on Aerial Robots using Visual-Inertial Fusion",
ICRA 2017): monocular visual-inertial odometry feeding a CUDA motion-stereo depth estimator, fused into a
TSDF mesh. ROS 1 (originally Indigo), C++ and CUDA, OpenCV 2.4 (`cv::gpu`), Ceres, PCL, OpenChisel. GPLv3.
No upstream Dockerfile or tests; last upstream commit May 2017.

## Layout (catkin workspace)

- `camera_model/` - camodocal subset (camera models / calibration, wide-angle lenses).
- `feature_tracker/` - KLT feature tracking; `config/euroc0_camera_calib.yaml` for EuRoC cam0.
- `self_calibration_estimator/` - sliding-window VIO with Ceres, IMU pre-integration, online extrinsic
  calibration; publishes `/self_calibration_estimator/path`. `launch/benchmark/*.launch` are EuRoC launches that
  depend on missing packages (`camera_synchronizer`, `benchmark_publisher`) and hard-coded paths.
- `stereo_mapper/` - the paper's GPU part: plane-sweep cost volume + SGM + sub-pixel depth in
  `src/calc_cost.cu` (CUDA arch hard-coded `sm_61` in `CMakeLists.txt`); `calib/euroc` parameters.
- `OpenChisel/` - modified OpenChisel (`open_chisel` + `chisel_ros`), TSDF + marching cubes; mesh on
  `/Chisel/full_mesh`.

## Build / run (upstream README)

Set `CUDA_NVCC_FLAGS` in `stereo_mapper/CMakeLists.txt`, install OpenCV, Eigen, Ceres, PCL (C++11), then
`catkin_make`. Run: `roslaunch stereo_mapper sample_all.launch`, `rosbag play sample.bag`, RViz with `sample.rviz`.
The sample bag (`http://uav.ust.hk/storage/sample.bag`) is now a 404, and the Dropbox bags in the README only
contain outputs (mesh, path), not camera + IMU input.

## Docker (replication)

- `Dockerfile` (`ros:noetic-ros-base-focal` + `cuda-nvcc-11-8` / `cuda-cudart-dev-11-8` from the NVIDIA apt
  repo; Ceres 1.14, PCL 1.10, OpenCV 4.2 from apt). Ports the 2016 code using only untracked files and edits on
  the build copy inside the image:
  - `docker/compat/opencv2/gpu/gpu.hpp` - `cv::gpu::GpuMat` (pitched `cudaMallocPitch`, allocated lazily: a CUDA
    call during static initialisation breaks registration of the `.cu` module) and `cv::gpu::remap` (host
    `cv::remap`); shims for `opencv2/contrib/contrib.hpp`, `opencv/cxeigen.hpp`, `cv_compat.h`.
  - `docker/g++-compat` - compiler wrapper used as `CMAKE_CXX_COMPILER`: strips `-march=native`/`-std=c++11`,
    forces C++14, adds `/usr/include/opencv4`, force-includes the OpenCV C-API constant headers.
  - sed/perl on the build copy: `sm_61` -> `sm_86`, drop `gpu_test`; OpenCV 4 `StereoBM::create`; delete
    `cv2eigen(K, K_eigen)` on an empty `K`; `cv::Mat m{rows, cols, CV_xx}` -> parentheses (OpenCV 4 treats braces
    as an initializer_list); `ceres::Problem` with `DO_NOT_TAKE_OWNERSHIP` (Ceres 1.14 `RemoveResidualBlock`
    double free).
  - `docker/patch_calc_cost.py` - `calc_cost.cu` texture references -> texture objects (driver 595 rejects
    texture references with `cudaErrorInvalidTexture`); kernels unchanged.
- `docker/fetch_euroc.sh` + `docker/remote_zip.py` - EuRoC MAV `V1_02_medium.bag` (1.25 GB) extracted with HTTP
  range requests from the ETH Research Collection `vicon_room1.zip` (the old ETH EuRoC server is gone).
  `run_demo.sh` calls it if the bag is missing from `/data`.
- `docker/euroc_mono.launch` - monocular EuRoC pipeline (cam0 + imu0): feature_tracker,
  self_calibration_estimator, stereo_mapper, chisel_ros, rosbag play (`bag`, `rate`, `start`, `duration` args);
  parameters from `benchmark/system.launch` (camera 0), `stereo_mapper/calib/euroc`, `chisel_ros/launch/sample.launch`.
- `docker/run_demo.sh` (default CMD): `run_demo.sh [bag] [duration_s=40] [rate=0.5] [start_s=10]`; starts roscore
  on the port of `ROS_MASTER_URI` (default 11399), the launch, and `docker/monitor.py`, which counts VIO poses,
  GPU depth maps, point clouds and mesh triangles, saves the mesh to `/out/vi_mean_mesh.ply`, computes ATE against
  the bag's Vicon `/vicon/firefly_sbx/firefly_sbx` (Umeyama SE3/Sim3) and prints `[demo] RESULT: PASS|FAIL`
  (PASS = ATE < 1 m, > 5 depth maps, non-empty mesh). ROS logs are copied to `/out/roslog`.

```bash
docker build --network=host --progress=plain -t osrr/dvorak0__vi-mean:demo .
docker/fetch_euroc.sh /path/to/data                          # 1.25 GB, optional (run_demo.sh fetches it)
docker run --rm --gpus all --network=host --name osrr_vimean \
    -e ROS_MASTER_URI=http://localhost:11399 \
    -v /path/to/data:/data -v /path/to/out:/out osrr/dvorak0__vi-mean:demo
```
GPU required (CUDA kernels built for sm_86, RTX 30xx); there is no CPU-only path for stereo_mapper. Image
~5 GB, build ~6 min, run ~2 min.

Replication result (2026-12-05): EuRoC V1_02 seconds 10-50: 390 VIO poses, ATE RMSE 0.144 m over 37.8 m
(Sim3 scale 0.977), 390 GPU depth maps (64% valid pixels, ~2 ms per update), OpenChisel mesh ~497k triangles,
`[demo] RESULT: PASS`.

Known issues: starting the bag at t=0 (static drone) makes the estimator initialise without excitation and diverge
(2.5 km path), hence `start=10` (the authors' EuRoC launches also skip the start). The Ceres ownership change
leaks the per-solve factors (a few MB over the demo). `cv::gpu::remap` (input undistortion) runs on the CPU in the
shim. Not the authors' data: EuRoC with the repo's EuRoC parameters.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/dvorak0__vi-mean:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/dvorak0__vi-mean:demo osrr/dvorak0__vi-mean:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
