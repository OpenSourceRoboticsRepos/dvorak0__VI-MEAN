---
venue: ICRA
year: 2017
repo: dvorak0__VI-MEAN
url: https://github.com/dvorak0/VI-MEAN
commit: 8b6a35a
paper: Real-time monocular dense mapping on aerial robots using visual-inertial fusion
languages: C++, CUDA
ros: ROS 1 Indigo (ported to ROS 1 Noetic)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/compat/{cv_compat.h,opencv2/gpu/gpu.hpp,opencv2/contrib/contrib.hpp,opencv/cxeigen.hpp}, docker/g++-compat, docker/patch_calc_cost.py, docker/euroc_mono.launch, docker/run_demo.sh, docker/monitor.py, docker/fetch_euroc.sh, docker/remote_zip.py
base_image: ros:noetic-ros-base-focal (+ CUDA 11.8 nvcc from the NVIDIA apt repo)
gpu_required: "yes"
data: downloaded EuRoC MAV V1_02_medium.bag (1.25 GB, range-extracted from the ETH Research Collection vicon_room1.zip)
demo: monocular VIO (feature_tracker + self_calibration_estimator) -> CUDA motion stereo/SGM depth maps (stereo_mapper) -> OpenChisel TSDF mesh on 40 s of EuRoC V1_02_medium (cam0 + imu0), ATE against the bag's Vicon ground truth
run_command: docker build --network=host --progress=plain -t osrr/dvorak0__vi-mean:demo . && docker/fetch_euroc.sh /path/data && docker run --rm --gpus all --network=host --name osrr_vimean -e ROS_MASTER_URI=http://localhost:11399 -v /path/data:/data -v /path/out:/out osrr/dvorak0__vi-mean:demo
result: success
result_detail: "EuRoC V1_02 (s 10-50): 390 VIO poses, ATE RMSE 0.144 m over 37.8 m (scale 0.977), 390 GPU depth maps (64% valid px, median 3.2 m, ~2 ms/update), OpenChisel mesh 497k triangles saved to PLY; RESULT: PASS"
fixes: authors' sample.bag 404 and old ETH EuRoC server gone -> range-extract V1_02_medium.bag from ETH Research Collection zip; OpenCV 2.4 cv::gpu -> GpuMat/remap shim with lazy cudaMallocPitch allocation (static-init CUDA call broke module registration); OpenCV 4 C-API constants force-included and C++14 via compiler wrapper; cv::Mat{r,c,type} brace-init -> parentheses (OpenCV 4 initializer_list ctor); StereoBM API; empty cv2eigen removed; Ceres 1.14 RemoveResidualBlock double free -> DO_NOT_TAKE_OWNERSHIP; CUDA texture references -> texture objects (driver 595 rejects them); sm_61 -> sm_86; monocular EuRoC launch (camera_synchronizer/benchmark_publisher missing); start bag at 10 s (static start makes VIO diverge)
image_size: 4.96 GB
build_minutes: 6
work_minutes: 85
date: "2026-12-05"
---

## Summary

VI-MEAN (Yang, Gao, Shen, ICRA 2017) builds and runs end-to-end on the RTX 3090 after porting the 2016 ROS Indigo / OpenCV 2.4 (gpu module) / CUDA sm_61 code to ROS Noetic + OpenCV 4 + CUDA 11.8 (sm_86) using only untracked files (compat headers, compiler wrapper, patches applied to the build copy inside the Docker image). The authors' sample bag is gone (404), so the demo uses EuRoC MAV V1_02_medium (monocular cam0 + imu0) with the repo's EuRoC parameters. On bag seconds 10-50 the full pipeline runs: sliding-window VIO tracks the Vicon trajectory with 0.144 m ATE RMSE over 37.8 m, the CUDA motion-stereo node produces a depth map per frame (~2 ms GPU update), and OpenChisel fuses them into a ~500k-triangle mesh saved as PLY.

## Repository

- Catkin workspace: `camera_model` (camodocal subset), `feature_tracker` (KLT), `self_calibration_estimator` (sliding-window VIO with Ceres, IMU pre-integration, online extrinsic calibration), `stereo_mapper` (CUDA plane-sweep cost volume + SGM + sub-pixel depth, `src/calc_cost.cu`), `OpenChisel` (`open_chisel` + `chisel_ros`, TSDF + marching cubes).
- No Dockerfile, no tests. README: sample.bag at uav.ust.hk (now 404) and Dropbox bags that only contain outputs (mesh, path), not raw camera+IMU input.
- EuRoC launch files exist (`self_calibration_estimator/launch/benchmark/*.launch`, `stereo_mapper/calib/euroc`, `feature_tracker/config/euroc0_camera_calib.yaml`) but depend on missing packages (`camera_synchronizer`, `benchmark_publisher`) and hard-coded paths.

## Steps

1. Data. `http://uav.ust.hk/storage/sample.bag` -> 404. The old EuRoC server (robotics.ethz.ch/~asl-datasets) is gone; the dataset now lives in the ETH Research Collection (DOI 10.3929/ethz-b-000690084) only as 6-12 GB zips per environment. The DSpace REST API lists the bitstreams; the server supports HTTP ranges, so `docker/remote_zip.py` (zipfile over a ranged HTTP file object) extracts just `vicon_room1/V1_02_medium/V1_02_medium.bag` (1.25 GB; V1_01_easy.bag is 2.1 GB, over the limit). ~6 min download.
2. Base: `ros:noetic-ros-base-focal` + `cuda-nvcc-11-8`/`cuda-cudart-dev-11-8` (CUDA 11.8 is the last with texture references and supports sm_86). Ceres 1.14, PCL 1.10, OpenCV 4.2 from apt.
3. OpenCV 2.4 port without editing upstream files: `docker/compat/opencv2/gpu/gpu.hpp` provides `cv::gpu::GpuMat` (pitched `cudaMallocPitch` memory; upload/download/setTo, `.data`/`.step` passed to the paper's CUDA kernels) and `cv::gpu::remap` (host `cv::remap` of the 376x240 image); shims for `opencv2/contrib/contrib.hpp` and `opencv/cxeigen.hpp`. `docker/g++-compat` is used as CMAKE_CXX_COMPILER: strips `-march=native`/`-std=c++11`, forces `-std=c++14` (PCL 1.10), adds `/usr/include/opencv4` and force-includes the OpenCV C-API constant headers.
4. Build errors and fixes: `imgcodecs_c.h` removed in 4.2 -> `legacy/constants_c.h`; `CATKIN_ENABLE_TESTING=OFF` breaks `target_link_libraries(integration ...)` -> left on; `cv::StereoBM::BASIC_PRESET` (unused KITTI benchmark code) -> `StereoBM::create`; `cuda_runtime.h` not found from feature_tracker (includes the gpu shim) -> CUDA include in CPATH. Image builds in ~6 min from scratch (apt ~4 min, catkin_make ~1.5 min).
5. Run 1: all three nodes aborted: `colRange` assertion (estimator), `!fixedSize()` (stereo_mapper), `goodFeaturesToTrack` mask size (feature_tracker). Cause: `cv::Mat m{rows, cols, CV_8U}` is an initializer_list (3x1 int vector) in OpenCV 4. Fix: perl rewrite to parentheses on the build copy (11 places).
6. Run 2: stereo_mapper `!fixedSize()` from `cv::cv2eigen(K, K_eigen)` with an empty `K` (no-op in 2.4) -> line deleted. Estimator "double free or corruption (out)" right after the first Ceres solve; gdb backtrace: `IMUFactor::push_back` in `marginalize()` on a factor freed by `problem.RemoveResidualBlock` (Ceres owns cost functions by default). Fix: construct the member `ceres::Problem` with `DO_NOT_TAKE_OWNERSHIP` (leaks the per-solve factors; fine for a demo).
7. Run 3-5: `CUDA error ... cudaUnbindTexture(tex2Dleft) code=18`, then `cudaBindTexture2D code=18` (invalid texture) -> `docker/patch_calc_cost.py` ports calc_cost.cu to texture objects (kernels unchanged via a `tex2D` macro, same border/linear/unnormalized sampler, objects copied to `__device__` symbols); then `cudaMemcpyToSymbol code=13` (invalid symbol). A 3-file test reproduced it: any CUDA call during static initialisation before the .cu's fat binary is registered makes that module's symbols/kernels unusable (link-order dependent). The global `StereoMapper mapper` allocates GpuMats in its constructor -> the shim now allocates lazily (`.data`/`.step` are proxies that allocate on first use).
8. Run 6: full pipeline PASS by counts, but the VIO diverged (2.5 km path). The bag starts with the drone static; the authors' own EuRoC launches skip the start (`rosbag play -s 6` for V1_01). Starting at 10 s: bounded trajectory in the Vicon room. Added an ATE check against the bag's `/vicon/firefly_sbx/firefly_sbx` (Umeyama alignment) to monitor.py; PASS requires ATE < 1 m, >5 depth maps and a non-empty mesh.

## Result

```
NVIDIA GeForce RTX 3090, 595.112.07
[monitor] t=18s path=64 ref/cur=64/64 depth=64 cloud=63 mesh_msgs=12 tris=33811
[monitor] t=51s path=227 ref/cur=227/227 depth=227 cloud=227 mesh_msgs=45 tris=184843
[monitor] t=84s path=390 ref/cur=390/390 depth=390 cloud=390 mesh_msgs=74 tris=456602
[monitor] bag playback finished
[demo] estimator: path poses=390, path length=38.78 m, last position=(-2.1689, 0.0602, 1.0947)
[demo] stereo_mapper (CUDA): depth maps=390, mean valid-pixel ratio=0.64, median depth=3.17 m, max cloud pts=90240
[demo] OpenChisel: mesh msgs=76, max triangles=497204, ply saved=True (/out/vi_mean_mesh.ply)
[demo] trajectory vs Vicon: 390 matched poses, GT length 37.8 m, ATE RMSE 0.144 m (SE3 align), 0.138 m (Sim3 align, scale 0.977)
[demo] RESULT: PASS
PW CUDA Time part 2: 0.317691ms
[INFO] ... update costs: 1.706091ms
```

The saved PLY (`/out/vi_mean_mesh.ply`, ASCII, ~1.5 M vertices / 0.5 M faces, 59 MB) is the dense map. Wall time ~1 min 45 s.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/dvorak0__VI-MEAN.git
cd dvorak0__VI-MEAN
docker build --network=host --progress=plain -t osrr/dvorak0__vi-mean:demo .
docker/fetch_euroc.sh /data/ecervera/replication_scratch/dvorak0__VI-MEAN/data      # 1.25 GB
docker run --rm --gpus all --network=host --name osrr_vimean -e ROS_MASTER_URI=http://localhost:11399 \
  -v /data/ecervera/replication_scratch/dvorak0__VI-MEAN/data:/data \
  -v /data/ecervera/replication_scratch/dvorak0__VI-MEAN/out:/out osrr/dvorak0__vi-mean:demo
# optional args: run_demo.sh [bag] [duration_s=40] [rate=0.5] [start_s=10]
```

Build log and run logs: `/data/ecervera/replication_scratch/dvorak0__VI-MEAN/{build.log,run_final.log}`, ROS logs in `out/roslog`.

## Limitations / notes

- Not the authors' data: their sample.bag is gone and the Dropbox bags only hold outputs; EuRoC V1_02_medium with the repo's EuRoC parameters (camera 0 of `benchmark/system.launch`, `stereo_mapper/calib/euroc`) is used instead. No numbers in the paper to compare against directly; the ATE (0.14 m) and the GPU timing (~2 ms per depth update vs. the paper's 10 Hz map) are consistent with a working system.
- Starting the bag at t=0 (drone static) makes the estimator initialise without excitation and diverge (path of 2.5 km); the demo starts at 10 s, as the authors' own EuRoC launches skip the start.
- `cv::gpu::remap` (input undistortion) runs on the CPU in the shim; the cost volume, SGM and depth extraction (the paper's GPU part) run in the original CUDA kernels, ported from texture references to texture objects. No CPU-only path exists for stereo_mapper.
- Ceres ownership change leaks the per-solve projection/marginalization factors (a few MB over the 40 s demo).
- Monitor uses `--network=host` with ROS master port 11399 (ROS 1, unique port instead of ROS_DOMAIN_ID).

## Comparison with Try to Start It! (2018)

The RA-L 2019 review (ref. [21], "VI-MEAN") listed the repository as ROS / C++ with dependencies OpenCV, Eigen, Ceres, OpenChisel and camodocal, and no operating system or ROS distribution (Table I). It was classed as "partial documentation": a dependency list but no installation steps, so the reviewer could not get past the prerequisites phase (Fig. 5). It is also among the repositories "not yet working" (Table V), with the error `chisel_ros: Missing resource pcl`. The paper reports no fix for it and no working Docker image.

- **Still the case:** the README is unchanged (latest commit May 2017). It still names no OS, ROS distribution or library versions, and `CUDA_NVCC_FLAGS` must be chosen by hand. The authors' sample.bag is now a 404 and the Dropbox bags hold only outputs, so the documented demo cannot be run as written.
- **Different failure:** the `pcl` resource error was not met here (PCL 1.10 from Ubuntu 20.04 apt, C++14). The blockers in this replication were the 2016-era stack (OpenCV 2.4 `cv::gpu`, CUDA texture references, Ceres 1.14 ownership, OpenCV 4 initialiser-list constructors) and missing EuRoC launch dependencies.
- **New:** all of these were bypassed with untracked shims and patches on the build copy, and the data was replaced by EuRoC V1_02_medium. Instead of the paper's build-only goal, the demo was run on a GPU and checked quantitatively: ATE 0.144 m against Vicon, 390 CUDA depth maps and a 497k-triangle mesh. The approach differs too: the 2018 study tried to build an image from the README, while here the build was adapted until the pipeline ran end to end.
