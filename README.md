# opencv_apps

[![ci](https://github.com/ros-perception/opencv_apps/actions/workflows/ci.yml/badge.svg?branch=indigo)](https://github.com/ros-perception/opencv_apps/actions/workflows/ci.yml)
[![doc](https://github.com/ros-perception/opencv_apps/actions/workflows/doc.yml/badge.svg?branch=indigo)](https://ros-perception.github.io/opencv_apps/)
[![License](https://img.shields.io/badge/license-BSD-blue)](package.xml)

[![jazzy](https://img.shields.io/ros/v/jazzy/opencv_apps)](https://index.ros.org/p/opencv_apps/#jazzy)
[![kilted](https://img.shields.io/ros/v/kilted/opencv_apps)](https://index.ros.org/p/opencv_apps/#kilted)
[![lyrical](https://img.shields.io/ros/v/lyrical/opencv_apps)](https://index.ros.org/p/opencv_apps/#lyrical)
[![noetic](https://img.shields.io/ros/v/noetic/opencv_apps)](https://index.ros.org/p/opencv_apps/#noetic)
[![ROS One](https://img.shields.io/endpoint?url=https://ros-perception.github.io/opencv_apps/media/ros_one.json)](https://ros.packages.techfak.net/)

<p align="center"><img src="https://raw.githubusercontent.com/ros-perception/opencv_apps/docs-media/opencv_apps_hero.gif" width="960" alt="opencv_apps: the input image, edge_detection, dnn_image_classification, dnn_pose_estimation, dnn_tracking, fback_flow and detection_3d"></p>

opencv_apps provides the ROS nodes that run the functions of [OpenCV](https://opencv.org/): image processing,
features, contours, optical flows, tracking, detection and recognition, and the deep learning models of `cv::dnn`.
Each node subscribes an image topic, and publishes its results as messages and as an image, so you can use the
functions of OpenCV just by running a launch file. The same source supports both ROS 1 and ROS 2.

```bash
sudo apt install ros-$ROS_DISTRO-opencv-apps ros-$ROS_DISTRO-image-publisher
# ROS 2, terminal 1: publish the USB camera as image (0: the number of the camera, /dev/video0)
ros2 run image_publisher image_publisher_node 0 --ros-args -r image_raw:=image
# ROS 2, terminal 2: the face detection on it
ros2 launch opencv_apps face_detection.launch.xml image:=image
# ROS 1 (ROS One), terminal 1: publish the USB camera as camera/image_raw (0: /dev/video0)
rosrun image_publisher image_publisher 0 __name:=camera
# ROS 1 (ROS One), terminal 2: the face detection on it
roslaunch opencv_apps face_detection.launch image:=camera/image_raw use_opencv4:=true
```

**Documentation: https://ros-perception.github.io/opencv_apps/** (the topics, the parameters and the usage of the
nodes)

## Run the dnn nodes on the GPU (CUDA, ROS 2)

The OpenCV of the distributions has no CUDA, so the launch files of the dnn nodes (`dnn_*.launch.xml`) run the node
in a docker image of OpenCV with CUDA with `use_cuda:=true` (by `scripts/run_in_docker`, with the GPUs, the network
and the shared memory of the host, so the other nodes on the host communicate with it as usual). The images are on
the GitHub Container Registry, and pulled at the first use (about 10 GB); the host needs the NVIDIA driver and the
NVIDIA Container Toolkit:

```bash
# OpenCV 4.12 with CUDA 12.8 (ghcr.io/ros-perception/opencv_apps:cuda, the default of cuda_image)
ros2 launch opencv_apps dnn_object_detection.launch.xml image:=/camera/image_raw use_cuda:=true
# OpenCV 5.1 with CUDA 13.3; its new engine runs a model on CUDA only if all its layers have CUDA, otherwise on the
# CPU (e.g. YOLOX-S, YuNet and SFace of opencv_zoo with OpenCV 5.1)
ros2 launch opencv_apps dnn_object_detection.launch.xml image:=/camera/image_raw use_cuda:=true \
  cuda_image:=ghcr.io/ros-perception/opencv_apps:opencv5-cuda
# or build the image (about an hour), in opencv_apps, with CUDA_ARCH_BIN of your GPU, e.g. 8.9 of RTX 40 series
docker build -f docker/cuda/Dockerfile --build-arg CUDA_ARCH_BIN=8.9 -t opencv_apps:cuda .
ros2 launch opencv_apps dnn_object_detection.launch.xml image:=/camera/image_raw use_cuda:=true cuda_image:=opencv_apps:cuda
```

The rates of all the models on the CPU and in both images are in [the documentation](https://ros-perception.github.io/opencv_apps/gpu.html). The rate of `~/detections` of dnn_object_detection (YOLOX-S, 640x640) for the images of 640x480 at 100 Hz, on AMD
Ryzen 9 7950X (16 cores) and NVIDIA GeForce RTX 4090:

| | OpenCV | backend | Hz |
|---|---|---|---|
| ROS 2 jazzy (apt) | 4.6 | CPU | 13.3 |
| `opencv_apps:cuda` | 4.12 | CUDA | 55.0 |
| `opencv_apps:cuda` | 4.12 | CPU (`backend:=cpu`) | 13.4 |
| `opencv_apps:opencv5-cuda` | 5.1 | CPU (falls back from CUDA) | 36.0 |

## Run on NVIDIA Jetson (JetPack 6 / 7)

| JetPack | Jetson Linux | Ubuntu | ROS 2 | OpenCV of Ubuntu |
|---|---|---|---|---|
| 6.2 (Orin) | 36 | 22.04 | humble | 4.5.4 |
| 7.2 (Orin and Thor) | 39 | 24.04 | jazzy | 4.6 |

JetPack installs its own OpenCV 4.8 (`libopencv-dev` of repo.download.nvidia.com, a newer version than that of
Ubuntu), which has neither opencv_contrib nor CUDA. opencv_apps does not use it: with it, `rgbd_odometry` (the rgbd
module of opencv_contrib) is not built, and the nodes load both the OpenCV of JetPack and the OpenCV of Ubuntu of
cv_bridge, and may crash (CMake warns of both). There are two choices, neither of which builds or changes OpenCV on the
Jetson. The examples run `rgbd_odometry` with an Intel RealSense camera
(`ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true`).

**1. Docker, with CUDA**: the docker image of opencv_apps for Jetson has ROS 2 and OpenCV with opencv_contrib built
with CUDA and cuDNN, so the dnn nodes also run on the GPU (`backend:=auto`, the default), and leaves the OpenCV of
JetPack on the host as it is. `jetson-humble` for JetPack 6.2 (Orin, CUDA 12.6) and `jetson-jazzy` for JetPack 7.2
(Orin and Thor, CUDA 13.2), built from [docker/jetson/Dockerfile](docker/jetson/Dockerfile). With the GPU
(`--runtime nvidia`), and with the network and the shared memory of the host as the user of the host
(`--net=host --ipc=host --user`, for the shared memory of DDS; and `-e ROS_DOMAIN_ID` if it is set), the nodes in the
container communicate with the nodes on the host as usual:

```bash
docker run --rm -it --runtime nvidia --net=host --ipc=host --user $(id -u):$(id -g) \
  ghcr.io/ros-perception/opencv_apps:jetson-jazzy \
  ros2 launch opencv_apps rgbd_odometry.launch.xml image:=/camera/camera/color/image_raw \
  depth:=/camera/camera/aligned_depth_to_color/image_raw camera_info:=/camera/camera/color/camera_info
# or build the image on the Jetson (about an hour or more), in opencv_apps; see the Dockerfile for JetPack 6.2
docker build -f docker/jetson/Dockerfile -t opencv_apps:jetson-jazzy .
```

**2. On the host, without CUDA**: the binary packages (e.g. `ros-jazzy-opencv-apps`) are linked with the OpenCV of
Ubuntu (with opencv_contrib, on the CPU), and run on JetPack as they are, with the OpenCV of JetPack installed. To build
opencv_apps from the source (e.g. for humble before its release), replace the OpenCV of JetPack by the OpenCV of
Ubuntu, which keeps the other packages of JetPack (CUDA, TensorRT, etc.) and of ROS:

```bash
# keep the OpenCV of Ubuntu (with opencv_contrib) instead of the OpenCV of JetPack, also at apt upgrade
sudo tee /etc/apt/preferences.d/opencv-ubuntu << 'EOF'
Package: libopencv* opencv-* python3-opencv
Pin: origin repo.download.nvidia.com
Pin-Priority: -1
EOF
sudo apt install --allow-downgrades libopencv-dev/$(lsb_release -cs) libopencv-contrib-dev python3-opencv
# then build opencv_apps in a workspace, and run it
ros2 launch opencv_apps rgbd_odometry.launch.xml image:=/camera/camera/color/image_raw \
  depth:=/camera/camera/aligned_depth_to_color/image_raw camera_info:=/camera/camera/color/camera_info
```

The CI builds and tests opencv_apps on arm64 with the Ubuntu and the apt repository of JetPack 6.2 and 7.2 (the second
choice), including the odometry and the 2D map of `launch/laser_odometry_slam.launch.xml`.

## What opencv_apps can do

The nodes are grouped by what they find, e.g. what the whole image shows (image classification), the bounding boxes of
the objects (object detection) or the regions of the pixels (segmentation). The nodes of a group publish the same kind
of results, mostly the same type of message on the same topic, so that one can replace another, e.g. `face_detection`
by `dnn_face_detection`. Each group lists the nodes by the distributions that they run on, and each tile shows the
main output of the node.

<!-- gallery begin, generated by doc/tools/generate_pages.py -->
### Image filters

Filter and transform the images: edges (also by DexiNed), histogram equalization, morphology, image pyramids, smoothing, thresholds, the Fourier transform, and the super resolution and the inpainting by a DNN. Output: the processed image in `~/image`.

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/adding_images.html"><img src="https://ros-perception.github.io/opencv_apps/media/adding_images_thumb.gif" width="200" alt="adding_images"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/adding_images.html"><code>adding_images</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/discrete_fourier_transform.html"><img src="https://ros-perception.github.io/opencv_apps/media/discrete_fourier_transform_thumb.gif" width="200" alt="discrete_fourier_transform"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/discrete_fourier_transform.html"><code>discrete_fourier_transform</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/edge_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/edge_detection_thumb.gif" width="200" alt="edge_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/edge_detection.html"><code>edge_detection</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/pyramids.html"><img src="https://ros-perception.github.io/opencv_apps/media/pyramids_thumb.gif" width="200" alt="pyramids"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/pyramids.html"><code>pyramids</code></a><br><sub>~/image</sub></td>
</tr>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/smoothing.html"><img src="https://ros-perception.github.io/opencv_apps/media/smoothing_thumb.gif" width="200" alt="smoothing"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/smoothing.html"><code>smoothing</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/threshold.html"><img src="https://ros-perception.github.io/opencv_apps/media/threshold_thumb.gif" width="200" alt="threshold"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/threshold.html"><code>threshold</code></a><br><sub>~/image</sub></td>
</tr>
</table>

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/equalize_histogram.html"><img src="https://ros-perception.github.io/opencv_apps/media/equalize_histogram_thumb.gif" width="200" alt="equalize_histogram"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/equalize_histogram.html"><code>equalize_histogram</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/morphology.html"><img src="https://ros-perception.github.io/opencv_apps/media/morphology_thumb.gif" width="200" alt="morphology"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/morphology.html"><code>morphology</code></a><br><sub>~/image</sub></td>
</tr>
</table>

**ROS 1 and ROS 2, with OpenCV built from source**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_edge_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_edge_detection_thumb.gif" width="200" alt="dnn_edge_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_edge_detection.html"><code>dnn_edge_detection</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_super_resolution.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_super_resolution_thumb.gif" width="200" alt="dnn_super_resolution"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_super_resolution.html"><code>dnn_super_resolution</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_inpainting.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_inpainting_thumb.gif" width="200" alt="dnn_inpainting"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_inpainting.html"><code>dnn_inpainting</code></a><br><sub>~/image</sub></td>
</tr>
</table>

### Features and shapes

Find the corners, the lines and the line segments, the circles and the blobs, and the contours with their bounding shapes, moments and convex hulls. Output: `~/corners` (Point2DArrayStamped), `~/lines` (LineArrayStamped), `~/circles` (CircleArrayStamped) and `~/contours` (ContourArrayStamped, `~/hulls` of convex_hull), by the kind of the features.

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/corner_harris.html"><img src="https://ros-perception.github.io/opencv_apps/media/corner_harris_thumb.gif" width="200" alt="corner_harris"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/corner_harris.html"><code>corner_harris</code></a><br><sub>~/corners</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/goodfeature_track.html"><img src="https://ros-perception.github.io/opencv_apps/media/goodfeature_track_thumb.gif" width="200" alt="goodfeature_track"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/goodfeature_track.html"><code>goodfeature_track</code></a><br><sub>~/corners</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/hough_lines.html"><img src="https://ros-perception.github.io/opencv_apps/media/hough_lines_thumb.gif" width="200" alt="hough_lines"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/hough_lines.html"><code>hough_lines</code></a><br><sub>~/lines</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/hough_circles.html"><img src="https://ros-perception.github.io/opencv_apps/media/hough_circles_thumb.gif" width="200" alt="hough_circles"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/hough_circles.html"><code>hough_circles</code></a><br><sub>~/circles</sub></td>
</tr>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/find_contours.html"><img src="https://ros-perception.github.io/opencv_apps/media/find_contours_thumb.gif" width="200" alt="find_contours"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/find_contours.html"><code>find_contours</code></a><br><sub>~/contours</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/general_contours.html"><img src="https://ros-perception.github.io/opencv_apps/media/general_contours_thumb.gif" width="200" alt="general_contours"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/general_contours.html"><code>general_contours</code></a><br><sub>~/contours</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/contour_moments.html"><img src="https://ros-perception.github.io/opencv_apps/media/contour_moments_thumb.gif" width="200" alt="contour_moments"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/contour_moments.html"><code>contour_moments</code></a><br><sub>~/contours</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/convex_hull.html"><img src="https://ros-perception.github.io/opencv_apps/media/convex_hull_thumb.gif" width="200" alt="convex_hull"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/convex_hull.html"><code>convex_hull</code></a><br><sub>~/hulls</sub></td>
</tr>
</table>

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/line_segment_detector.html"><img src="https://ros-perception.github.io/opencv_apps/media/line_segment_detector_thumb.gif" width="200" alt="line_segment_detector"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/line_segment_detector.html"><code>line_segment_detector</code></a><br><sub>~/lines</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/blob_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/blob_detection_thumb.gif" width="200" alt="blob_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/blob_detection.html"><code>blob_detection</code></a><br><sub>~/circles</sub></td>
</tr>
</table>

### Segmentation

Divide the image into regions by the class of each pixel: the pixels in a range of colors, the foreground, the connected regions, the classes of a DNN, and the object given by a box or points. Output: the mask or label image, `~/image` of the color filters and background_subtraction, `~/label` of dnn_semantic_segmentation, `~/mask` of dnn_interactive_segmentation, and `~/contours` (ContourArrayStamped) of the regions of segment_objects, watershed_segmentation and dnn_interactive_segmentation.

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/hsv_color_filter.html"><img src="https://ros-perception.github.io/opencv_apps/media/hsv_color_filter_thumb.gif" width="200" alt="hsv_color_filter"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/hsv_color_filter.html"><code>hsv_color_filter</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/hls_color_filter.html"><img src="https://ros-perception.github.io/opencv_apps/media/hls_color_filter_thumb.gif" width="200" alt="hls_color_filter"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/hls_color_filter.html"><code>hls_color_filter</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/rgb_color_filter.html"><img src="https://ros-perception.github.io/opencv_apps/media/rgb_color_filter_thumb.gif" width="200" alt="rgb_color_filter"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/rgb_color_filter.html"><code>rgb_color_filter</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/segment_objects.html"><img src="https://ros-perception.github.io/opencv_apps/media/segment_objects_thumb.gif" width="200" alt="segment_objects"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/segment_objects.html"><code>segment_objects</code></a><br><sub>~/contours</sub></td>
</tr>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/watershed_segmentation.html"><img src="https://ros-perception.github.io/opencv_apps/media/watershed_segmentation_thumb.gif" width="200" alt="watershed_segmentation"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/watershed_segmentation.html"><code>watershed_segmentation</code></a><br><sub>~/contours</sub></td>
</tr>
</table>

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/lab_color_filter.html"><img src="https://ros-perception.github.io/opencv_apps/media/lab_color_filter_thumb.gif" width="200" alt="lab_color_filter"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/lab_color_filter.html"><code>lab_color_filter</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/background_subtraction.html"><img src="https://ros-perception.github.io/opencv_apps/media/background_subtraction_thumb.gif" width="200" alt="background_subtraction"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/background_subtraction.html"><code>background_subtraction</code></a><br><sub>~/image</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_semantic_segmentation.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_semantic_segmentation_thumb.gif" width="200" alt="dnn_semantic_segmentation"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_semantic_segmentation.html"><code>dnn_semantic_segmentation</code></a><br><sub>~/label</sub></td>
</tr>
</table>

**ROS 2: lyrical and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_interactive_segmentation.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_interactive_segmentation_thumb.gif" width="200" alt="dnn_interactive_segmentation"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_interactive_segmentation.html"><code>dnn_interactive_segmentation</code></a><br><sub>~/mask</sub></td>
</tr>
</table>

### Image classification

Find what the whole image shows, the classes of ImageNet. Output: `~/detections` (DetectionArrayStamped), the classes with their scores.

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_image_classification.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_image_classification_thumb.gif" width="200" alt="dnn_image_classification"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_image_classification.html"><code>dnn_image_classification</code></a><br><sub>~/detections</sub></td>
</tr>
</table>

### Object detection

Find the bounding boxes of the people (HOG of people_detect) and the objects (YOLO of dnn_object_detection: YOLOX, YOLOv4 and the other models of cv::dnn), and re-identify the people of `~/detections` over the images by their appearance (dnn_person_reid, a post-process of the detections). Output: `~/detections` (DetectionArrayStamped), with the id of each person in `data` for dnn_person_reid.

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/people_detect.html"><img src="https://ros-perception.github.io/opencv_apps/media/people_detect_thumb.gif" width="200" alt="people_detect"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/people_detect.html"><code>people_detect</code></a><br><sub>~/detections</sub></td>
</tr>
</table>

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_object_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_object_detection_thumb.gif" width="200" alt="dnn_object_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_object_detection.html"><code>dnn_object_detection</code></a><br><sub>~/detections</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_person_reid.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_person_reid_thumb.gif" width="200" alt="dnn_person_reid"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_person_reid.html"><code>dnn_person_reid</code></a><br><sub>~/detections</sub></td>
</tr>
</table>

### Codes and markers

Find and decode QR codes, barcodes and ArUco markers. Output: `~/detections` (DetectionArrayStamped), with the decoded data and the corners.

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/qrcode_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/qrcode_detection_thumb.gif" width="200" alt="qrcode_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/qrcode_detection.html"><code>qrcode_detection</code></a><br><sub>~/detections</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/barcode_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/barcode_detection_thumb.gif" width="200" alt="barcode_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/barcode_detection.html"><code>barcode_detection</code></a><br><sub>~/detections</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/aruco_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/aruco_detection_thumb.gif" width="200" alt="aruco_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/aruco_detection.html"><code>aruco_detection</code></a><br><sub>~/detections</sub></td>
</tr>
</table>

### Text detection and recognition

Find the texts and read them (OCR). Output: `~/detections` (DetectionArrayStamped), with the recognized text.

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_text_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_text_detection_thumb.gif" width="200" alt="dnn_text_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_text_detection.html"><code>dnn_text_detection</code></a><br><sub>~/detections</sub></td>
</tr>
</table>

### Faces

Detect and recognize the faces and their expressions. Output: `~/faces` (FaceArrayStamped).

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/face_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/face_detection_thumb.gif" width="200" alt="face_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/face_detection.html"><code>face_detection</code></a><br><sub>~/faces</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/face_recognition.html"><img src="https://ros-perception.github.io/opencv_apps/media/face_recognition_thumb.gif" width="200" alt="face_recognition"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/face_recognition.html"><code>face_recognition</code></a><br><sub>~/faces</sub></td>
</tr>
</table>

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_face_detection.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_face_detection_thumb.gif" width="200" alt="dnn_face_detection"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_face_detection.html"><code>dnn_face_detection</code></a><br><sub>~/faces</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_face_recognition.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_face_recognition_thumb.gif" width="200" alt="dnn_face_recognition"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_face_recognition.html"><code>dnn_face_recognition</code></a><br><sub>~/faces</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_facial_expression_recognition.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_facial_expression_recognition_thumb.gif" width="200" alt="dnn_facial_expression_recognition"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_facial_expression_recognition.html"><code>dnn_facial_expression_recognition</code></a><br><sub>~/faces</sub></td>
</tr>
</table>

### Human and hand poses

Estimate the poses of the people and the hands. Output: `~/skeletons` (SkeletonArrayStamped).

**ROS 2: lyrical and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_pose_estimation.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_pose_estimation_thumb.gif" width="200" alt="dnn_pose_estimation"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_pose_estimation.html"><code>dnn_pose_estimation</code></a><br><sub>~/skeletons</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_hand_pose_estimation.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_hand_pose_estimation_thumb.gif" width="200" alt="dnn_hand_pose_estimation"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_hand_pose_estimation.html"><code>dnn_hand_pose_estimation</code></a><br><sub>~/skeletons</sub></td>
</tr>
</table>

### Tracking

Track a target given by `set_roi` or the mouse. Output: `~/output` (RectArrayStamped), `~/track_box` (RotatedRectStamped) of camshift.

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/camshift.html"><img src="https://ros-perception.github.io/opencv_apps/media/camshift_thumb.gif" width="200" alt="camshift"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/camshift.html"><code>camshift</code></a><br><sub>~/track_box</sub></td>
</tr>
</table>

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/tracking.html"><img src="https://ros-perception.github.io/opencv_apps/media/tracking_thumb.gif" width="200" alt="tracking"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/tracking.html"><code>tracking</code></a><br><sub>~/output</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/match_template.html"><img src="https://ros-perception.github.io/opencv_apps/media/match_template_thumb.gif" width="200" alt="match_template"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/match_template.html"><code>match_template</code></a><br><sub>~/output</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_tracking.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_tracking_thumb.gif" width="200" alt="dnn_tracking"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_tracking.html"><code>dnn_tracking</code></a><br><sub>~/output</sub></td>
</tr>
</table>

### Optical flow and motion

Estimate the motion of the image. Output: `~/flows` (FlowArrayStamped), `~/shift` (Point2DStamped) of phase_corr.

**ROS 1: noetic and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/fback_flow.html"><img src="https://ros-perception.github.io/opencv_apps/media/fback_flow_thumb.gif" width="200" alt="fback_flow"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/fback_flow.html"><code>fback_flow</code></a><br><sub>~/flows</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/lk_flow.html"><img src="https://ros-perception.github.io/opencv_apps/media/lk_flow_thumb.gif" width="200" alt="lk_flow"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/lk_flow.html"><code>lk_flow</code></a><br><sub>~/flows</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/simple_flow.html"><img src="https://ros-perception.github.io/opencv_apps/media/simple_flow_thumb.gif" width="200" alt="simple_flow"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/simple_flow.html"><code>simple_flow</code></a><br><sub>~/flows</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/phase_corr.html"><img src="https://ros-perception.github.io/opencv_apps/media/phase_corr_thumb.gif" width="200" alt="phase_corr"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/phase_corr.html"><code>phase_corr</code></a><br><sub>~/shift</sub></td>
</tr>
</table>

**ROS 2: lyrical and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_optical_flow.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_optical_flow_thumb.gif" width="200" alt="dnn_optical_flow"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_optical_flow.html"><code>dnn_optical_flow</code></a><br><sub>~/flows</sub></td>
</tr>
</table>

### Histogram comparison

Compare the color histogram of the image with a reference. Output: `~/distance` (Float64).

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/compare_histogram.html"><img src="https://ros-perception.github.io/opencv_apps/media/compare_histogram_thumb.gif" width="200" alt="compare_histogram"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/compare_histogram.html"><code>compare_histogram</code></a><br><sub>~/distance</sub></td>
</tr>
</table>

### Depth and 3D localization

Estimate the depth of a color image by a DNN, and localize the objects, the faces, the tracked targets and the human and hand skeletons of the nodes above in 3D, with a depth image of an RGB-D camera or of the depth estimation, or a point cloud of a LiDAR, and publish their TF frames. Output: `~/inverse_depth` or `~/depth` (Image) of dnn_depth_estimation, and `~/detections` (vision_msgs/Detection3DArray), `~/markers` (for rviz) and the TF frames of detection_3d.

<img src="https://raw.githubusercontent.com/ros-perception/opencv_apps/indigo/doc/images/detection_3d_pipeline.svg" alt="the pipeline of detection_3d" width="900">

<img src="https://raw.githubusercontent.com/ros-perception/opencv_apps/docs-media/detection_3d_skeletons_rviz.gif" alt="detection_3d of the human skeletons in rviz" width="900">

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_depth_estimation.html"><img src="https://ros-perception.github.io/opencv_apps/media/dnn_depth_estimation_thumb.gif" width="200" alt="dnn_depth_estimation"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/dnn_depth_estimation.html"><code>dnn_depth_estimation</code></a><br><sub>~/inverse_depth</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/detection_3d.html"><img src="https://ros-perception.github.io/opencv_apps/media/detection_3d_thumb.gif" width="200" alt="detection_3d"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/detection_3d.html"><code>detection_3d</code></a><br><sub>~/detections</sub></td>
</tr>
</table>

### Odometry and maps

Estimate the motion of the robot by an RGB-D camera or a LiDAR (e.g. Livox), as the odometry for slam_toolbox (the 2D map) and Nav2 instead of the odometry of the wheels, and build the 3D map and the 3D trajectory. Output: `~/odom` (nav_msgs/Odometry), the TF odom -> base_frame, `~/path` (nav_msgs/Path) and `~/map` (PointCloud2, the 3D map).

**ROS 1: ROS One and later, ROS 2: jazzy and later**

<table>
<tr>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/rgbd_odometry.html"><img src="https://ros-perception.github.io/opencv_apps/media/rgbd_odometry_thumb.gif" width="200" alt="rgbd_odometry"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/rgbd_odometry.html"><code>rgbd_odometry</code></a><br><sub>~/odom, ~/map</sub></td>
<td align="center" width="25%"><a href="https://ros-perception.github.io/opencv_apps/nodes/laser_odometry.html"><img src="https://ros-perception.github.io/opencv_apps/media/laser_odometry_thumb.gif" width="200" alt="laser_odometry"></a><br><a href="https://ros-perception.github.io/opencv_apps/nodes/laser_odometry.html"><code>laser_odometry</code></a><br><sub>~/odom, ~/map</sub></td>
</tr>
</table>
<!-- gallery end -->

The demo videos are made of [Tears of Steel](https://mango.blender.org/) (CC BY 3.0, Blender Foundation) and the
clips of Wikimedia Commons, see [the credits](https://ros-perception.github.io/opencv_apps/credits.html).
