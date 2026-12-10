# VI-MEAN (ICRA 2017) - Visual-Inertial monocular dense mapping:
#   feature_tracker + self_calibration_estimator (sliding-window VIO, Ceres)
#   -> stereo_mapper (CUDA motion stereo + SGM on the GPU) -> OpenChisel TSDF mesh.
#
# Port of the 2016 ROS Indigo / OpenCV 2.4 code to ROS Noetic (OpenCV 4) + CUDA 11.8 (sm_86, RTX 30xx),
# done only with files in docker/ (upstream files untouched):
#   docker/compat/opencv2/gpu/gpu.hpp  cv::gpu::GpuMat/remap shim (cudaMallocPitch device buffers)
#   docker/g++-compat                  compiler wrapper (C++14, OpenCV 4 C-API constants, no -march=native)
#   sed on the build copy of stereo_mapper/CMakeLists.txt: CUDA arch sm_61 -> sm_86, drop gpu_test;
#   sed on the build copy of stereo_mapper_node.cpp: OpenCV 2.4 StereoBM (unused benchmark code) -> OpenCV 4 API,
#   drop cv2eigen(K /*empty*/, K_eigen) (a silent no-op in OpenCV 2.4, an assertion in OpenCV 4);
#   perl on the build copy: cv::Mat m{rows, cols, CV_xx} -> m(rows, cols, CV_xx) (OpenCV 4 treats braces as an
#   initializer_list and builds a 3x1 vector instead, which crashed all three nodes);
#   sed on the build copy of self_calibration_estimator.h: ceres::Problem with DO_NOT_TAKE_OWNERSHIP (Ceres 1.14
#   deletes owned cost functions in RemoveResidualBlock; the estimator re-uses its IMU factors -> double free);
#   docker/patch_calc_cost.py on the build copy of calc_cost.cu: texture references -> texture objects (the
#   host driver 595 rejects texture references at run time with cudaErrorInvalidTexture)
#
# Build:
#   docker build --network=host --progress=plain -t osrr/dvorak0__vi-mean:demo .
# Data (EuRoC V1_02_medium.bag, 1.25 GB, extracted from the ETH Research Collection zip by range requests):
#   docker/fetch_euroc.sh /path/to/data          (or let run_demo.sh fetch it into the mounted /data)
# Run the headless demo (bag seconds 10-50 at 0.5x, ~2 min; prints per-stage counts, ATE vs Vicon and
# "[demo] RESULT: PASS|FAIL"; TSDF mesh saved to /out/vi_mean_mesh.ply, ROS logs to /out/roslog):
#   docker run --rm --gpus all --network=host --name osrr_vimean \
#       -e ROS_MASTER_URI=http://localhost:11399 \
#       -v /path/to/data:/data -v /path/to/out:/out osrr/dvorak0__vi-mean:demo
#   (args: run_demo.sh [bag] [duration_s=40] [rate=0.5] [start_s=10]; starting at t=0 (static drone) makes the
#    estimator initialise without excitation and diverge)

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends wget gnupg ca-certificates \
    && wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb \
    && dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb \
    && apt-get update && apt-get install -y --no-install-recommends \
        cuda-nvcc-11-8 cuda-cudart-dev-11-8 \
        build-essential cmake python3-numpy python3-catkin-tools \
        libceres-dev libgoogle-glog-dev libtbb-dev libeigen3-dev libpcl-dev libopencv-dev \
        ros-noetic-cv-bridge ros-noetic-pcl-ros ros-noetic-tf ros-noetic-dynamic-reconfigure \
        ros-noetic-cmake-modules ros-noetic-message-filters ros-noetic-rosbag ros-noetic-image-transport \
        ros-noetic-visualization-msgs ros-noetic-nav-msgs ros-noetic-stereo-msgs \
    && rm -rf /var/lib/apt/lists/*

ENV PATH=/usr/local/cuda-11.8/bin:${PATH} \
    CUDA_HOME=/usr/local/cuda-11.8 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility

COPY docker/compat /opt/compat
COPY docker/g++-compat /opt/compat/g++-compat
COPY . /catkin_ws/src/VI-MEAN
RUN cd /catkin_ws/src/VI-MEAN \
    && sed -i 's/arch=compute_61,code=sm_61/arch=compute_86,code=sm_86/' stereo_mapper/CMakeLists.txt \
    && sed -i '/catkin_add_gtest(gpu_test/d; /target_link_libraries(gpu_test/d' stereo_mapper/CMakeLists.txt \
    && sed -i 's/^cv::StereoBM bm(cv::StereoBM::BASIC_PRESET, 128, 21);/cv::Ptr<cv::StereoBM> bm = cv::StereoBM::create(128, 21);/; s/^    bm(img_ll, img_rr, disp_16);/    bm->compute(img_ll, img_rr, disp_16);/; /^    cv::cv2eigen(K, K_eigen);/d' stereo_mapper/src/stereo_mapper_node.cpp \
    && find . -type f \( -name '*.cpp' -o -name '*.cc' -o -name '*.h' \) | xargs perl -0pi -e 's/\b(\w+)\s*\{(\s*[^{};]*?,\s*CV_\w+(?:\s*,[^{};]*?)?)\s*\}/$1($2)/g' \
    && sed -i 's/^\(\s*\)ceres::Problem problem;/\1static ceres::Problem::Options vimean_problem_options() { ceres::Problem::Options o; o.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP; o.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP; return o; }\n\1ceres::Problem problem{vimean_problem_options()};/' self_calibration_estimator/src/self_calibration_estimator.h \
    && python3 docker/patch_calc_cost.py stereo_mapper/src/calc_cost.cu \
    && grep -n 'vimean_problem_options' self_calibration_estimator/src/self_calibration_estimator.h \
    && grep -rn 'mask (\|img_graph(1000\|cv::Mat P(3' --include=*.cpp . 

ENV CPATH=/opt/ros/noetic/include:/catkin_ws/devel/include:/usr/local/cuda-11.8/include
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/opt/compat/g++-compat \
         -j$(nproc)

COPY docker /opt/vimean_docker
WORKDIR /catkin_ws
CMD ["/opt/vimean_docker/run_demo.sh"]
