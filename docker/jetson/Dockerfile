# ROS 2 with OpenCV and opencv_contrib built with CUDA and cuDNN, and opencv_apps built with it, for NVIDIA Jetson
# (arm64): the dnn nodes run on the GPU of the Jetson, and the container does not use the OpenCV of JetPack of the host
# (4.8, without opencv_contrib and CUDA), so nothing of OpenCV is built or changed on the host. From the top of
# opencv_apps, on the Jetson (or an arm64 machine), about an hour or more:
#   JetPack 7.2 (Orin and Thor, CUDA 13.2, Ubuntu 24.04, jazzy), the default:
#     docker build -f docker/jetson/Dockerfile -t opencv_apps:jetson-jazzy .
#   JetPack 6.2 (Orin, CUDA 12.6, Ubuntu 22.04, humble):
#     docker build -f docker/jetson/Dockerfile --build-arg BASE_IMAGE=nvcr.io/nvidia/l4t-jetpack:r36.4.0 \
#       --build-arg ROS_DISTRO=humble --build-arg CUDA_ARCH_BIN=8.7 -t opencv_apps:jetson-humble .
# and run a launch file of opencv_apps with the GPU (--runtime nvidia), e.g. (see "Run on NVIDIA Jetson" of README.md)
#   docker run --rm -it --runtime nvidia --net=host --ipc=host --user $(id -u):$(id -g) opencv_apps:jetson-jazzy \
#     ros2 launch opencv_apps dnn_object_detection.launch.xml image:=/camera/camera/color/image_raw
# JetPack 7.2 uses the CUDA images of NGC (the same driver of Orin and Thor since JetPack 7.2), JetPack 6 the image of
# JetPack (l4t-jetpack, with CUDA and cuDNN of JetPack 6).
ARG BASE_IMAGE=nvcr.io/nvidia/cuda:13.2.1-cudnn-devel-ubuntu24.04
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git curl ca-certificates gnupg lsb-release \
      libcurl4-openssl-dev libjpeg-dev libpng-dev libtiff-dev libavcodec-dev libavformat-dev libswscale-dev \
      libgtk-3-dev python3-numpy python3-dev libboost-python-dev \
    && rm -rf /var/lib/apt/lists/*

# OpenCV and opencv_contrib with CUDA and cuDNN for cv::dnn, for the GPUs of Orin (8.7) and Thor (11.0 of CUDA 13); the
# CUDA image processing modules of opencv_contrib are not used by opencv_apps and skipped
ARG OPENCV_VERSION=4.14.0
ARG CUDA_ARCH_BIN="8.7;11.0"
RUN git clone --depth 1 -b ${OPENCV_VERSION} https://github.com/opencv/opencv.git /src/opencv \
    && git clone --depth 1 -b ${OPENCV_VERSION} https://github.com/opencv/opencv_contrib.git /src/opencv_contrib \
    && cmake -S /src/opencv -B /src/opencv/build -G Ninja \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/opencv \
      -DOPENCV_EXTRA_MODULES_PATH=/src/opencv_contrib/modules \
      -DWITH_CUDA=ON -DWITH_CUDNN=ON -DOPENCV_DNN_CUDA=ON -DCUDA_ARCH_BIN=${CUDA_ARCH_BIN} -DCUDA_ARCH_PTX= \
      -DBUILD_opencv_cudaarithm=OFF -DBUILD_opencv_cudabgsegm=OFF -DBUILD_opencv_cudacodec=OFF \
      -DBUILD_opencv_cudafeatures2d=OFF -DBUILD_opencv_cudafilters=OFF -DBUILD_opencv_cudaimgproc=OFF \
      -DBUILD_opencv_cudalegacy=OFF -DBUILD_opencv_cudaobjdetect=OFF -DBUILD_opencv_cudaoptflow=OFF \
      -DBUILD_opencv_cudastereo=OFF -DBUILD_opencv_cudawarping=OFF \
      -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_python3=OFF -DBUILD_JAVA=OFF \
    && cmake --build /src/opencv/build \
    && cmake --install /src/opencv/build \
    && rm -rf /src/opencv /src/opencv_contrib
ENV LD_LIBRARY_PATH=/opt/opencv/lib:${LD_LIBRARY_PATH}

# ROS 2, the dependencies of opencv_apps but cv_bridge, and those of the example of SLAM of the odometry
# (launch/laser_odometry_slam.launch.xml)
ARG ROS_DISTRO=jazzy
ENV ROS_DISTRO=${ROS_DISTRO}
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-base python3-colcon-common-extensions \
      ros-${ROS_DISTRO}-image-transport ros-${ROS_DISTRO}-message-filters ros-${ROS_DISTRO}-rclcpp-components \
      ros-${ROS_DISTRO}-geometry-msgs ros-${ROS_DISTRO}-nav-msgs ros-${ROS_DISTRO}-sensor-msgs \
      ros-${ROS_DISTRO}-std-msgs ros-${ROS_DISTRO}-std-srvs ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-vision-msgs \
      ros-${ROS_DISTRO}-visualization-msgs \
      ros-${ROS_DISTRO}-pointcloud-to-laserscan ros-${ROS_DISTRO}-slam-toolbox \
    && rm -rf /var/lib/apt/lists/*

# cv_bridge built with the OpenCV above (the binary one links the OpenCV of Ubuntu), and opencv_apps
ARG VISION_OPENCV_VERSION=4.1.0
RUN mkdir -p /ws/src && git clone --depth 1 -b ${VISION_OPENCV_VERSION} https://github.com/ros-perception/vision_opencv.git /ws/src/vision_opencv \
    && touch /ws/src/vision_opencv/image_geometry/COLCON_IGNORE \
    && . /opt/ros/${ROS_DISTRO}/setup.sh && cd /ws \
    && colcon build --packages-select cv_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DOpenCV_DIR=/opt/opencv/lib/cmake/opencv4
COPY . /ws/src/opencv_apps
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && cd /ws && . install/setup.sh \
    && colcon build --packages-select opencv_apps --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DOpenCV_DIR=/opt/opencv/lib/cmake/opencv4

# the commands of docker run (e.g. ros2 launch) with ROS and opencv_apps, and the logs of ROS of any user (--user of
# the host, for the shared memory of DDS with the nodes on the host)
RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/%s/setup.bash --\nsource /ws/install/setup.bash --\nexec "$@"\n' ${ROS_DISTRO} \
      > /ros_entrypoint.sh && chmod +x /ros_entrypoint.sh
ENV ROS_HOME=/tmp/.ros
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
WORKDIR /ws
