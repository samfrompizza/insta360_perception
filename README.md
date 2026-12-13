# Insta360 Perception

C++17 and ROS 2 packages for detecting ArUco markers in panoramic video and estimating their range and bearing in the camera body frame. The pipeline accepts equirectangular (ERP) and dual-fisheye frames.

- [`insta360_geometry`](insta360_geometry) maps image pixels to camera-frame bearings and back through a common camera model.
- [`insta360_cv`](insta360_cv) detects ArUco markers and estimates range with a projection-specific pose estimator. The ROS 2 node publishes structured detections and an optional visualization.

Both packages keep the core algorithms separate from their ROS 2 nodes. The tests cover pixel-to-bearing round trips, ERP seams and poles, and range estimation on synthetic markers. They run without a camera.

## Build and test

With a sourced ROS 2 installation and `colcon`, run:

```sh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/samfrompizza/insta360_perception.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to insta360_cv
source install/setup.bash

colcon test --packages-select insta360_geometry insta360_cv
colcon test-result --verbose
```

## Run the detector

```sh
# Subscribe to /equirectangular/image
ros2 run insta360_cv aruco_detector_node --ros-args -p mode:=erp

# Subscribe to /dual_fisheye/image
ros2 run insta360_cv aruco_detector_node --ros-args -p mode:=fisheye
```

Supply a compatible image publisher and set the marker size and camera parameters for your setup. See the [detection package](insta360_cv) for parameter defaults and message fields.

The bringup and autopilot folders contain integration scaffolding. For a standalone capture and replay tool, see [Omnidirectional Projection](https://github.com/samfrompizza/omnidirectional-projection).
