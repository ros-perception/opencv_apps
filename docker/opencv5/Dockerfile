# OpenCV 5 and opencv_contrib built from the source (CPU only), to build and test opencv_apps with OpenCV 5 (the CI and
# locally), with the target ros2 (the default, the last one: ROS 2 lyrical on Ubuntu 26.04, and cv_bridge of
# https://github.com/ros-perception/vision_opencv/pull/572 (Support OpenCV5), as cv_bridge of the distributions
# requires OpenCV 4) or ros1 (ROS One on Ubuntu 24.04, and cv_bridge of noetic patched for OpenCV 5):
#   docker build -t opencv_apps_opencv5 docker/opencv5
#   docker run --rm -v $PWD:/ws/src/opencv_apps:ro opencv_apps_opencv5 bash -c \
#     '. /opt/ros/lyrical/setup.sh && . install/setup.sh && colcon build --packages-select opencv_apps'
#   docker build --target ros1 --build-arg BASE_IMAGE=ubuntu:24.04 -t opencv_apps_opencv5_ros1 docker/opencv5
#   docker run --rm -v $PWD:/ws/src/opencv_apps:ro opencv_apps_opencv5_ros1 bash -c \
#     '. /opt/ros/one/setup.sh && catkin build opencv_apps'
ARG BASE_IMAGE=ubuntu:26.04
FROM ${BASE_IMAGE} AS opencv

ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git curl ca-certificates gnupg lsb-release \
      libcurl4-openssl-dev libjpeg-dev libpng-dev libtiff-dev libavcodec-dev libavformat-dev libswscale-dev \
      python3-numpy python3-dev libboost-python-dev \
    && rm -rf /var/lib/apt/lists/*

# OpenCV and opencv_contrib (CPU only; without the GUI, Java, Python and the tests)
ARG OPENCV_VERSION=5.1.0
RUN git clone --depth 1 -b ${OPENCV_VERSION} https://github.com/opencv/opencv.git /src/opencv \
    && git clone --depth 1 -b ${OPENCV_VERSION} https://github.com/opencv/opencv_contrib.git /src/opencv_contrib \
    && cmake -S /src/opencv -B /src/opencv/build -G Ninja \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/opencv \
      -DOPENCV_EXTRA_MODULES_PATH=/src/opencv_contrib/modules \
      -DWITH_CUDA=OFF -DBUILD_opencv_gapi=OFF \
      -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_python3=OFF -DBUILD_JAVA=OFF \
    && cmake --build /src/opencv/build \
    && cmake --install /src/opencv/build \
    && rm -rf /src/opencv /src/opencv_contrib
ENV LD_LIBRARY_PATH=/opt/opencv/lib

# ROS One, the dependencies of opencv_apps of ROS 1 but cv_bridge, and of its tests (python3-opencv of Ubuntu for the
# scripts of the tests only, e.g. test/publish_rgbd.py)
FROM opencv AS ros1
RUN mkdir -p /etc/apt/keyrings \
    && curl -sSL https://ros.packages.techfak.net/gpg.key -o /etc/apt/keyrings/ros-one-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-one-keyring.gpg] https://ros.packages.techfak.net $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ros-one-ros-base ros-one-catkin python3-catkin-tools \
      ros-one-dynamic-reconfigure ros-one-image-transport ros-one-nodelet ros-one-class-loader \
      ros-one-message-generation ros-one-message-runtime ros-one-geometry-msgs ros-one-nav-msgs ros-one-sensor-msgs \
      ros-one-std-msgs ros-one-std-srvs ros-one-tf2-ros ros-one-vision-msgs ros-one-visualization-msgs \
      ros-one-rostest python3-opencv \
    && rm -rf /var/lib/apt/lists/*

# cv_bridge of noetic (as ROS One) built with the OpenCV above, patched (as docker/cuda/Dockerfile) to find OpenCV 5 and
# to include the headers of the C API (types_c.h), which OpenCV 5 removed, only when they exist; in the (merged) devel space of
# /ws, where opencv_apps of /ws/src/opencv_apps is built
RUN mkdir -p /ws/src && git clone --depth 1 -b noetic https://github.com/ros-perception/vision_opencv.git /ws/src/vision_opencv \
    && touch /ws/src/vision_opencv/image_geometry/CATKIN_IGNORE /ws/src/vision_opencv/vision_opencv/CATKIN_IGNORE \
    && cd /ws/src/vision_opencv/cv_bridge \
    && sed -i 's/^find_package(OpenCV 4 QUIET)/find_package(OpenCV 5 QUIET)\nif(OpenCV_FOUND)\n  set(_opencv_version 5)\nelse()\n  find_package(OpenCV 4 QUIET)\nendif()/' CMakeLists.txt \
    && sed -i -E 's@^#include [<"](opencv2/(imgproc|core)/types_c\.h)[>"]@#if __has_include(<\1>)\n#include <\1>\n#endif@' \
      include/cv_bridge/cv_bridge.h src/module_opencv4.cpp \
    && . /opt/ros/one/setup.sh && cd /ws \
    && catkin config --extend /opt/ros/one --merge-devel \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=/opt/opencv/lib/cmake/opencv5 \
    && catkin build --no-status cv_bridge
WORKDIR /ws

FROM opencv AS ros2
# ROS 2 lyrical, the dependencies of opencv_apps but cv_bridge (and the packages which depend on OpenCV 4)
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ros-lyrical-ros-base python3-colcon-common-extensions \
      ros-lyrical-image-transport ros-lyrical-message-filters ros-lyrical-rclcpp-components \
      ros-lyrical-geometry-msgs ros-lyrical-nav-msgs ros-lyrical-sensor-msgs ros-lyrical-std-msgs ros-lyrical-std-srvs \
      ros-lyrical-tf2-ros ros-lyrical-vision-msgs ros-lyrical-visualization-msgs ros-lyrical-ament-lint-auto \
    && rm -rf /var/lib/apt/lists/*

# cv_bridge of vision_opencv#572 (8a58068837 of jmackay2/vision_opencv), built with the OpenCV above, in /ws
ARG VISION_OPENCV_COMMIT=8a58068837
RUN mkdir -p /ws/src && git clone https://github.com/jmackay2/vision_opencv.git /ws/src/vision_opencv \
    && git -C /ws/src/vision_opencv checkout ${VISION_OPENCV_COMMIT} \
    && touch /ws/src/vision_opencv/image_geometry/COLCON_IGNORE \
    && . /opt/ros/lyrical/setup.sh && cd /ws \
    && colcon build --packages-select cv_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release \
      -DOpenCV_DIR=/opt/opencv/lib/cmake/opencv5
WORKDIR /ws
