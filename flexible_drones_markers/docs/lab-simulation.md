# CHRISLab marker simulation demo

This walkthrough runs the CNU SERC lab's simulated PiHawk in the `drone_lab`
world. It follows the lab's Ubuntu 24.04, ROS 2 Kilted, and Gazebo Ionic setup.
Kilted has reached end of life, so use `rosdep update --include-eol-distros`
to include it when updating the dependency index.
[Gazebo and ROS compatibility](https://gazebosim.org/docs/ionic/ros_installation/) · [Kilted release status](https://discourse.openrobotics.org/t/kilted-kaiju-officially-end-of-life-swag-sale/60473)

## Demo dependencies

Install the workspace tools from the [standard installation guide](../../README.md#install-from-source)
and use Kilted for this demo workspace. Add these sources to the same workspace
as this repository. Their manifests describe the demo stack's system
dependencies. The camera and marker manifests cover the standalone packages.

| Source repository or stack | What the demo uses |
| --- | --- |
| `flexible_drones` | Core and message packages, plus `flexible_drones_description` for the PiHawk model and RViz launch |
| `flexible_drones_gazebo` | Gazebo world, simulated PiHawk, ROS–Gazebo bridge, and simulated camera topics |
| `chris_serc_deployment` | SERC deployment data, including the `pihawks` roster and `px5` configuration |
| `flexible_drones_flexbe` | Flexible Drones states and the `search` behavior |
| FlexBE Behavior Engine and FlexBE WebUI | Runs the behavior and provides the browser UI. Use source checkouts or released ROS packages according to the Flexible Drones workspace instructions. |

In a demo workspace that already contains this repository under `src/`,
import the companion repositories if they are missing. The upstream manifest
includes the ArduCopter, Crazyflie, and OptiTrack backends because the SERC
deployment package declares them. The manifest lists the SERC deployment as
a commented example, so clone that repository separately.
[Flexible Drones workspace setup](https://github.com/CNURobotics/flexible_drones#workspace-setup) · [Upstream workspace manifest](https://github.com/CNURobotics/flexible_drones/blob/alpha/flexible_drones.repos)

```bash
sudo apt install python3-vcstool
cd src
git clone --branch alpha https://github.com/CNURobotics/flexible_drones.git
vcs import < flexible_drones/flexible_drones.repos
git clone --branch alpha https://github.com/CNURobotics/chris_serc_deployment.git
cd ..
```

After adding the demo sources, resolve their declared dependencies and build
from the demo workspace root. This step installs the Gazebo integration and
RViz dependencies declared by the demo packages and builds the source
packages in the workspace.

```bash
source /opt/ros/kilted/setup.bash
rosdep update --include-eol-distros
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-up-to \
  flexible_drones_markers chris_serc_deployment flexible_drones_flexbe
```

Install [the optional AprilTag backend](../README.md#optional-apriltag-detector)
if you want to run the AprilTag variant.

## Run the ArUco demo

Run these in each terminal after building the workspace. If your
workspace provides a convenience setup script, source it before launching ROS 2
or Gazebo processes. That script should source the ROS installation and
workspace overlay, and may also export `FASTDDS_DEFAULT_PROFILES_FILE` and
`FASTRTPS_DEFAULT_PROFILES_FILE` to a Fast DDS profile with a 16 MiB SHM segment
for raw simulation images.
[Fast DDS shared-memory setup](../../flexible_drones_camera/README.md#fast-dds-shared-memory-for-local-raw-images)

```bash
export WORKSPACE_ROOT="$HOME/your_workspace"
cd "$WORKSPACE_ROOT"
source /opt/ros/kilted/setup.bash
source install/setup.bash
# Optional: source your workspace's convenience setup script instead.
```

The search behavior uses the `px5` drone name and the marker detector topic
`/px5/marker/id`. Set the FlexBE `target_marker_id` to `0` or `1` to match a
marker in the ArUco scene.

Terminal 1: build and source the workspace once, then start the drone lab world.

```bash
ros2 launch flexible_drones_gazebo bringup_drone_lab.launch.py
```

Terminal 2: source the same workspace and spawn the simulated PiHawk used by
the behavior.

```bash
ros2 launch flexible_drones_gazebo bringup_drones.launch.py \
  deployment_package:=chris_serc_deployment \
  deployment:=pihawks \
  fliers:="[px5]"
```

Terminal 3: spawn the floor markers into the running Gazebo world. Restart
Gazebo or remove old marker entities before rerunning this command.

```bash
ros2 launch flexible_drones_markers spawn_markers.launch.py world:=drone_lab
```

Terminal 4: open RViz for the simulated drone before starting the marker detector.
Launch RViz with simulation time enabled.

```bash
ros2 launch flexible_drones_description bringup_rviz.launch.py \
  fliers:="[px5]" use_sim_time:=true
```

Terminal 5: run only the marker detector against the simulated camera topics.
Gazebo publishes `/px5/image_raw` and `/px5/camera_info`, so do not launch the
physical camera node for simulation. Start this after RViz is already visible;
starting the detector first can prevent RViz from creating its main window on
this setup.

```bash
ros2 run flexible_drones_markers marker_detector_node \
  --ros-args \
  -r __ns:=/px5 \
  -p use_sim_time:=true \
  -p image_topic:=image_raw \
  -p publish_compressed:=false \
  -p target_frame:=map \
  -p detector_type:=aruco \
  -p dictionary:=DICT_4X4_50 \
  -p marker_length:=0.186 \
  -p marker_frame_prefix:=marker_
```

Terminal 6: start FlexBE with simulation time. In the WebUI, select the
`search` behavior, set `drone_name` to `px5`, set `target_marker_id` to `0` or
`1`, then start execution.

```bash
ros2 launch flexbe_webui flexbe_full.launch.py use_sim_time:=true
```

Useful checks while the system is running:

```bash
ros2 topic echo /px5/marker/id
ros2 action list | grep px5
```

## AprilTag simulation

Start the `drone_lab` world and the `px5` drone using the steps above. Replace
the ArUco spawn and detector commands with the commands below. The AprilTag
scene contains one floor tag with ID `7`. [AprilTag scene](../config/gazebo_apriltags.yaml)

```bash
ros2 launch flexible_drones_markers spawn_markers.launch.py \
  world:=drone_lab \
  config_file:="$(ros2 pkg prefix --share flexible_drones_markers)/config/gazebo_apriltags.yaml"
```

In another terminal, source the demo workspace, then activate the AprilTag
environment and source its overlay as described in the
[AprilTag installation instructions](../README.md#optional-apriltag-detector).
`family:=tag36h11` matches the scene's `DICT_APRILTAG_36h11` texture, and
`tag_size:=0.186` matches its encoded side length.

```bash
ros2 run flexible_drones_markers marker_detector_node --ros-args \
  -r __ns:=/px5 \
  -p use_sim_time:=true \
  -p image_topic:=image_raw \
  -p publish_compressed:=false \
  -p target_frame:=map \
  -p detector_type:=apriltag \
  -p family:=tag36h11 \
  -p tag_size:=0.186 \
  -p marker_frame_prefix:=marker_
```

With the tag in view, `/px5/marker/id` should report `7`. Poses are published
on `/px5/marker/pose` when TF can transform the detection into `map`. If using
the FlexBE search behavior, set `target_marker_id` to `7`.

```bash
ros2 topic echo /px5/marker/id
```
