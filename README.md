# Flexible Drones Camera and Markers

This repository contains two ROS 2 packages for camera capture and fiducial
marker detection in the Flexible Drones stack.

- Camera bringup, image republishing, calibration, and mounting transforms.
  [Camera package guide](flexible_drones_camera/README.md)
- Marker detection, combined bringup, Gazebo simulation, and recording and
  replay. [Marker package guide](flexible_drones_markers/README.md)

## Install from source

Start with ROS 2 Jazzy on Ubuntu 24.04 and the ROS 2 apt repository configured.
ROS Base is sufficient for the source build.
[ROS 2 Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

Install the workspace tools and initialize rosdep once per machine. If rosdep
is already initialized, skip `sudo rosdep init`. Run `rosdep update` as your
regular user.

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep
sudo rosdep init
rosdep update
```

Clone the repository into a workspace, resolve dependencies, and build both
packages from the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/markers_ws/src
cd ~/markers_ws
git clone https://github.com/CNURobotics/flexible_drones_markers.git src/flexible_drones_markers
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-up-to flexible_drones_markers
source install/setup.bash
ros2 launch flexible_drones_markers bringup_markers.launch.py --show-args
```

The final command should list the combined launch file's arguments. Source the
workspace's `install/setup.bash` in each new terminal before running its nodes
or launch files.

### What rosdep installs

`rosdep` reads the two `package.xml` manifests and installs declared
dependencies through the system package manager on Ubuntu. These include OpenCV
for the default ArUco detector, ROS image and TF libraries, the `ros_gz_sim`
integration for spawning markers, and rosbag2 with MCAP support. `--ignore-src`
tells rosdep to skip packages already present in the workspace source tree.
Clone any required source repositories before running rosdep. `colcon` builds
the source packages and creates the workspace overlay.

Install optional components separately for the workflows that use them.

- [AprilTag detection](flexible_drones_markers/README.md#optional-apriltag-detector)
  needs the `dt-apriltags` Python package. The default ArUco detector works
  without it.
- [Raspberry Pi CSI capture](flexible_drones_camera/README.md#optional-picamera2-backend)
  needs the board's camera stack and Picamera2. An OpenCV-compatible capture
  device can use the default dependencies.
- [Camera calibration](flexible_drones_camera/README.md#camera-calibration-with-compressed-transport)
  uses the separate `camera_calibration` tool. Install it on the workstation
  when calibrating a camera.
- [CHRISLab simulation demo](flexible_drones_markers/docs/lab-simulation.md)
  requires additional Flexible Drones source repositories and FlexBE. Add
  them to the demo workspace before running rosdep there.

## Contributing

See the [contribution guide](CONTRIBUTING.md) for development, testing, and pull requests.

## License

Copyright 2026 Christopher Newport University, Capable Humanitarian Robotics
and Intelligent Systems Lab (CHRISLab).

Licensed under the Apache License, Version 2.0. [LICENSE](LICENSE)
