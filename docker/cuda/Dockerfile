# OpenCV and opencv_contrib built with CUDA and cuDNN, and opencv_apps built with it, to run the dnn nodes on the GPU by
# use_cuda:=true of their launch files (scripts/run_in_docker), of ROS 2 (the target ros2, the default) or of ROS 1
# (the target ros1, ROS One). The stage opencv builds OpenCV, and the two targets of the same OpenCV share its layers.
# From the top of opencv_apps:
#   OpenCV 4.12, CUDA 12.8 (ghcr.io/ros-perception/opencv_apps:cuda-ros2 and :cuda-ros1):
#     docker build -f docker/cuda/Dockerfile --target ros2 -t opencv_apps:cuda-ros2 .
#     docker build -f docker/cuda/Dockerfile --target ros1 -t opencv_apps:cuda-ros1 .
#   OpenCV 5.1 (:opencv5-cuda-ros2 of lyrical on Ubuntu 26.04 and CUDA 13.3, :opencv5-cuda-ros1 of ROS One on Ubuntu
#   24.04 and CUDA 12.8), e.g. for LaMa of dnn_inpainting:
#     docker build -f docker/cuda/Dockerfile --target ros2 --build-arg OPENCV_VERSION=5.1.0 \
#       --build-arg BASE_IMAGE=nvidia/cuda:13.3.1-cudnn-devel-ubuntu26.04 --build-arg ROS_DISTRO=lyrical \
#       --build-arg VISION_OPENCV_REPOSITORY=https://github.com/jmackay2/vision_opencv.git \
#       --build-arg VISION_OPENCV_VERSION=8a580688370ff308fd059af529916f053fe423d1 -t opencv_apps:opencv5-cuda-ros2 .
#     docker build -f docker/cuda/Dockerfile --target ros1 --build-arg OPENCV_VERSION=5.1.0 \
#       -t opencv_apps:opencv5-cuda-ros1 .
# The host needs the NVIDIA driver of the CUDA of BASE_IMAGE or later (12.8, or 13.3, e.g. 610) and the NVIDIA
# Container Toolkit. CUDA_ARCH_BIN is the compute capabilities of the GPUs (e.g. 8.9 of RTX 40 series), fewer for a
# shorter build of OpenCV (about an hour). With OpenCV 5.1, its new engine runs a model on CUDA only if all the layers
# of the model have CUDA, otherwise on the CPU (e.g. YOLOX-S, YuNet and SFace of opencv_zoo run on the CPU).
ARG BASE_IMAGE=nvidia/cuda:12.8.1-cudnn-devel-ubuntu24.04

FROM ${BASE_IMAGE} AS opencv

ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git curl ca-certificates gnupg lsb-release \
      libcurl4-openssl-dev libjpeg-dev libpng-dev libtiff-dev libavcodec-dev libavformat-dev libswscale-dev \
      libgtk-3-dev python3-numpy python3-dev libboost-python-dev \
    && rm -rf /var/lib/apt/lists/*

# OpenCV and opencv_contrib with CUDA and cuDNN for cv::dnn; the CUDA image processing modules of opencv_contrib are
# not used by opencv_apps and skipped, and gapi of OpenCV 5 too
ARG OPENCV_VERSION=4.12.0
ARG CUDA_ARCH_BIN="7.5;8.6;8.9;9.0"
RUN git clone --depth 1 -b ${OPENCV_VERSION} https://github.com/opencv/opencv.git /src/opencv \
    && git clone --depth 1 -b ${OPENCV_VERSION} https://github.com/opencv/opencv_contrib.git /src/opencv_contrib \
    && if [ "${OPENCV_VERSION%%.*}" -ge 5 ]; then extra_args=-DBUILD_opencv_gapi=OFF; else extra_args=; fi \
    && cmake -S /src/opencv -B /src/opencv/build -G Ninja \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/opencv \
      -DOPENCV_EXTRA_MODULES_PATH=/src/opencv_contrib/modules \
      -DWITH_CUDA=ON -DWITH_CUDNN=ON -DOPENCV_DNN_CUDA=ON -DCUDA_ARCH_BIN=${CUDA_ARCH_BIN} -DCUDA_ARCH_PTX= \
      -DBUILD_opencv_cudaarithm=OFF -DBUILD_opencv_cudabgsegm=OFF -DBUILD_opencv_cudacodec=OFF \
      -DBUILD_opencv_cudafeatures2d=OFF -DBUILD_opencv_cudafilters=OFF -DBUILD_opencv_cudaimgproc=OFF \
      -DBUILD_opencv_cudalegacy=OFF -DBUILD_opencv_cudaobjdetect=OFF -DBUILD_opencv_cudaoptflow=OFF \
      -DBUILD_opencv_cudastereo=OFF -DBUILD_opencv_cudawarping=OFF $extra_args \
      -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_python3=OFF -DBUILD_JAVA=OFF \
    && cmake --build /src/opencv/build \
    && cmake --install /src/opencv/build \
    && rm -rf /src/opencv /src/opencv_contrib
ENV LD_LIBRARY_PATH=/opt/opencv/lib

# ROS One (ROS 1 on Ubuntu 24.04, https://ros.packages.techfak.net), the dependencies of opencv_apps of ROS 1 but
# cv_bridge (and the OpenCV of Ubuntu)
FROM opencv AS ros1
RUN curl -sSL https://ros.packages.techfak.net/gpg.key -o /etc/apt/keyrings/ros-one-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-one-keyring.gpg] https://ros.packages.techfak.net $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ros-one-ros-base ros-one-catkin python3-catkin-tools \
      ros-one-dynamic-reconfigure ros-one-image-transport ros-one-nodelet ros-one-class-loader \
      ros-one-message-generation ros-one-message-runtime ros-one-geometry-msgs ros-one-nav-msgs ros-one-sensor-msgs \
      ros-one-std-msgs ros-one-std-srvs ros-one-tf2-ros ros-one-vision-msgs ros-one-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# cv_bridge (vision_opencv of noetic, as ROS One) built with the OpenCV above (the binary one links the OpenCV 4.6 of
# Ubuntu), and opencv_apps, in the install space /ws/install (scripts/run_in_docker); with OpenCV 5, as cv_bridge of
# noetic looks for OpenCV 4 or 3 and includes the headers of the C API (types_c.h), which OpenCV 5 removed, it is
# patched to find OpenCV 5 and to include them only when they exist
ARG ROS1_VISION_OPENCV_VERSION=noetic
RUN mkdir -p /ws/src && git clone --depth 1 -b ${ROS1_VISION_OPENCV_VERSION} https://github.com/ros-perception/vision_opencv.git /ws/src/vision_opencv \
    && touch /ws/src/vision_opencv/image_geometry/CATKIN_IGNORE /ws/src/vision_opencv/vision_opencv/CATKIN_IGNORE \
    && cd /ws/src/vision_opencv/cv_bridge \
    && if [ -d /opt/opencv/lib/cmake/opencv5 ]; then \
         sed -i 's/^find_package(OpenCV 4 QUIET)/find_package(OpenCV 5 QUIET)\nif(OpenCV_FOUND)\n  set(_opencv_version 5)\nelse()\n  find_package(OpenCV 4 QUIET)\nendif()/' CMakeLists.txt \
         && sed -i -E 's@^#include [<"](opencv2/(imgproc|core)/types_c\.h)[>"]@#if __has_include(<\1>)\n#include <\1>\n#endif@' \
           include/cv_bridge/cv_bridge.h src/module_opencv4.cpp; \
       fi \
    && . /opt/ros/one/setup.sh && cd /ws \
    && catkin config --install --install-space /ws/install --extend /opt/ros/one \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF -DOpenCV_DIR=$(echo /opt/opencv/lib/cmake/opencv*) \
    && catkin build --no-status cv_bridge
COPY . /ws/src/opencv_apps
RUN . /opt/ros/one/setup.sh && cd /ws && catkin build --no-status opencv_apps && rm -rf /ws/build /ws/logs
WORKDIR /ws

# ROS 2 (ROS_DISTRO of the Ubuntu of BASE_IMAGE), the dependencies of opencv_apps but cv_bridge
FROM opencv AS ros2
ARG ROS_DISTRO=jazzy
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-base python3-colcon-common-extensions \
      ros-${ROS_DISTRO}-image-transport ros-${ROS_DISTRO}-message-filters ros-${ROS_DISTRO}-rclcpp-components \
      ros-${ROS_DISTRO}-geometry-msgs ros-${ROS_DISTRO}-nav-msgs ros-${ROS_DISTRO}-sensor-msgs \
      ros-${ROS_DISTRO}-std-msgs ros-${ROS_DISTRO}-std-srvs ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-vision-msgs ros-${ROS_DISTRO}-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# cv_bridge built with the OpenCV above (the binary one links the OpenCV of Ubuntu), of VISION_OPENCV_VERSION (a tag,
# a branch or a commit) of VISION_OPENCV_REPOSITORY: with OpenCV 5, the commit of
# https://github.com/ros-perception/vision_opencv/pull/572 (Support OpenCV5) of jmackay2/vision_opencv; and opencv_apps
ARG VISION_OPENCV_REPOSITORY=https://github.com/ros-perception/vision_opencv.git
ARG VISION_OPENCV_VERSION=4.1.0
RUN mkdir -p /ws/src/vision_opencv && cd /ws/src/vision_opencv \
    && git init -q && git fetch -q --depth 1 ${VISION_OPENCV_REPOSITORY} ${VISION_OPENCV_VERSION} \
    && git checkout -q FETCH_HEAD \
    && touch /ws/src/vision_opencv/image_geometry/COLCON_IGNORE \
    && . /opt/ros/${ROS_DISTRO}/setup.sh && cd /ws \
    && colcon build --packages-select cv_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DOpenCV_DIR=$(echo /opt/opencv/lib/cmake/opencv*)
COPY . /ws/src/opencv_apps
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && cd /ws && . install/setup.sh \
    && colcon build --packages-select opencv_apps --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DOpenCV_DIR=$(echo /opt/opencv/lib/cmake/opencv*)
WORKDIR /ws
