# Flexible Drones Markers

This ROS 2 package detects fiducial markers, publishes their poses in a configured
TF frame, spawns marker scenes in Gazebo, and records runs for replay.

## Build

Follow the [workspace installation guide](../README.md#install-from-source)
to install dependencies and build both packages. The marker build includes
the camera package used by the combined bringup and both detectors for image conversion.
[Camera package guide](../flexible_drones_camera/README.md) · [Example detector parameters](config/markers.yaml)

## Standalone camera quick start

With the workspace sourced and a camera connected, run the camera and ArUco
detector together. Use the camera optical frame to get camera-relative poses
without an external transform to `map`.

```bash
ros2 launch flexible_drones_markers bringup_markers.launch.py \
  target_frame:=camera_optical_frame marker_length:=0.186
```

Show a `DICT_4X4_50` marker and substitute its measured black square side
length in metres. In another sourced terminal, run
`ros2 topic echo /camera/marker/pose` or `ros2 topic echo /camera/marker/id`.
Calibrate the camera for accurate range. To use the default `map` target,
provide a TF chain from the camera optical frame to `map` at the image timestamp.

## Nodes

### `marker_detector_node`

Subscribes to the camera image, runs a configurable detector backend, and
publishes the detected marker ID and its pose in the requested TF frame.

| Topic | Type | Direction |
|---|---|---|
| `camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | subscribe |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | subscribe |
| `marker/id` | `std_msgs/String` | publish |
| `marker/pose` | `geometry_msgs/PoseStamped` | publish |

The ID and pose topics are separate. IDs have no timestamp and poses carry
no marker ID. An ID can arrive without a pose when TF lookup fails or the
detector rejects calibration. With multiple markers, pairing messages by
arrival order can associate a pose with the wrong ID. For a specific marker,
look up its TF frame (for example, `marker_7`) at the image timestamp with
`broadcast_tf` enabled. The `unknown` ID has no pose.

Both built-in detectors accept raw `bgr8`, `rgb8` and `mono8` images or
compressed JPEG and PNG images. Convert other raw encodings upstream.
ArUco accepts flat and column-shaped marker ID arrays from OpenCV 4 and 5.

Key parameters:

| Parameter | Default | Description |
|---|---|---|
| `image_topic` | `camera/image_raw` | Base image subscription topic |
| `camera_info_topic` | sibling of `image_topic` | Camera calibration topic |
| `id_topic` | `marker/id` | Detected marker ID |
| `pose_topic` | `marker/pose` | Transformed marker pose |
| `target_frame` | `map` | TF frame for published pose |
| `tf_timeout` | `0.1` | TF lookup timeout (seconds) |
| `detector_type` | `aruco` | Detector backend (see below) |
| `calibration_source` | `auto` | `auto`, `camera_info`, or `parameters` |
| `publish_unknown_id` | `true` | Publish `"unknown"` when nothing detected |
| `publish_compressed` | `true` | Append `/compressed` and subscribe to compressed images |
| `broadcast_tf` | `true` | Broadcast detected marker frames under `target_frame` |
| `marker_frame_prefix` | `marker_` | Prefix for detected marker TF child names |

Marker poses and TF use the camera-to-target transform at the image timestamp.
Use a fixed `target_frame`, such as `map` or `odom`, so the last detection
does not move with the camera after the marker leaves view. TF is broadcast
only for successfully transformed detections; it is not refreshed when a marker
is no longer visible, so later timestamped lookups can fail with extrapolation.

For correct height and range, set `marker_length` to the encoded black square's
physical side length, excluding its white backing. The supplied Gazebo markers
use a black square side length of `0.186` m, matching the ArUco default. An
undersized value underestimates camera-to-marker distance and can place a ground
marker above the ground. Also check the camera calibration and mounting TF.
[Camera calibration](../flexible_drones_camera/README.md#camera-calibration-with-compressed-transport) · [Camera mounting TF](../flexible_drones_camera/README.md#camera-mounting-tf)

The image and camera info subscriptions use best-effort, volatile QoS with
depth 1. The marker ID and pose publishers use reliable, volatile QoS with
depth 10.

### Raw and rectified detector inputs

Both ArUco and AprilTag can use raw or rectified images. Pair the image with the
`CameraInfo` that describes its pixels. The topics below use the `px5` namespace.

| Image topic | Calibration topic | `publish_compressed` |
|---|---|---|
| `/px5/image_raw/compressed` | `/px5/camera_info` | `true` |
| `/px5/image_raw` | `/px5/camera_info` | `false` |
| `/px5/rectified/image_rect` | `/px5/rectified/camera_info` | `false` |

For a standard pinhole camera, the detector can consume the Pi's compressed
stream directly. ArUco uses the original distortion coefficients when estimating
pose. AprilTag uses them to undistort the image before detection. For an
`equidistant` fisheye camera, use the rectified pair. The republisher applies the
fisheye model and publishes the new intrinsics with zero distortion.
When using `CameraInfo`, both detectors publish IDs only for unsupported
distortion models or coefficient counts until compatible calibration arrives.
Use `plumb_bob` or `rational_polynomial` for pinhole calibration. An empty
model is accepted only with an empty coefficient list.
[Enable camera rectification](../flexible_drones_camera/README.md#optional-rectification)

Run the detector on the rectified stream after starting the republisher.

```bash
ros2 run flexible_drones_markers marker_detector_node --ros-args \
  -r __ns:=/px5 \
  -p image_topic:=rectified/image_rect \
  -p camera_info_topic:=rectified/camera_info \
  -p publish_compressed:=false \
  -p calibration_source:=camera_info
```

## Detector Backends

The detector backend is selected with the `detector_type` parameter.  Use a
registry shortname or a fully-qualified Python class path:

| `detector_type` | Class | Notes |
|---|---|---|
| `aruco` | `ArucoDetector` | OpenCV ArUco detection and pose estimation |
| `apriltag` | `AprilTagDetector` | AprilTag detection and pose estimation with `dt-apriltags` |
| `my_pkg.my_module.MyDetector` | custom | Any class that subclasses `MarkerDetectorBase` |

### Optional AprilTag detector

Install `dt-apriltags` separately if you use `detector_type:=apriltag`. On
Ubuntu, use a virtual environment based on the system Python so the detector
can still import ROS and the system OpenCV package. From the workspace root
with ROS sourced and the standard dependencies already installed, run:

```bash
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
source .venv/bin/activate
python3 -m pip install dt-apriltags
python3 -c 'from dt_apriltags import Detector; import rclpy, cv2'
python3 "$(command -v colcon)" --log-base log-apriltag build \
  --build-base build-apriltag --install-base install-apriltag \
  --symlink-install --packages-up-to flexible_drones_markers
```

The build uses the virtual environment's Python for the installed node
executables. In terminals that run the AprilTag detector, activate the virtual
environment and source `install-apriltag/local_setup.bash` after sourcing the
ROS underlay and any other workspace overlay.

### Adding a Custom Detector

1. Subclass `MarkerDetectorBase`:

```python
from flexible_drones_markers.detection.marker_detector_base import MarkerDetectorBase

class MyDetector(MarkerDetectorBase):

    def declare_parameters(self):
        return [*super().declare_parameters(), ('my_param', 'default_value')]

    def setup(self, logger, params):
        super().setup(logger, params)
        # configure from params dict

    def detect(self, image_msg):
        # ... run detection on image_msg ...
        if found:
            return [(str(marker_id), pose_stamped_in_camera_frame)]
        return []

    def update_camera_info(self, camera_info):
        # Optional hook for detectors that estimate pose from camera calibration.
        pass
```

2. Pass the class path at launch:

```bash
ros2 launch flexible_drones_markers bringup_markers.launch.py \
  detector_type:=my_pkg.my_module.MyDetector
```

### ArUco Detector Parameters

| Parameter | Default | Description |
|---|---|---|
| `dictionary` | `DICT_4X4_50` | ArUco dictionary |
| `marker_length` | `0.186` | Physical marker side length (metres) |
| `calibration_source` | `auto` | Prefer parameter calibration when `camera_matrix` is set; otherwise use CameraInfo |
| `camera_matrix` | `[]` | 9-float flattened 3×3 intrinsic matrix; empty → rough estimate |
| `dist_coeffs` | `[0,0,0,0,0]` | Distortion coefficients |

### AprilTag Detector Parameters

For combined camera and detector bringup, set the encoded side length to match
the physical tag. This example uses the 0.186 m tag from the sample scene.

```bash
ros2 launch flexible_drones_markers bringup_markers.launch.py \
  detector_type:=apriltag family:=tag36h11 tag_size:=0.186
```

The default detector remains ArUco. Its size parameter is `marker_length` in metres.


| Parameter | Default | Description |
|---|---|---|
| `family` | `tag36h11` | Tag family name accepted by `dt-apriltags` |
| `tag_size` | `0.25` | Encoded tag side length in metres, excluding the white backing |
| `calibration_source` | `auto` | Use parameter calibration when `camera_matrix` is set or fall back to `CameraInfo` |
| `camera_matrix` | `[]` | Row-major 3×3 intrinsic matrix as nine floats. With no usable calibration, the detector estimates intrinsics from the image size |
| `dist_coeffs` | `[0.0, 0.0, 0.0, 0.0, 0.0]` | OpenCV pinhole distortion coefficients for parameter calibration |

Gazebo uses OpenCV's `dictionary: DICT_APRILTAG_36h11` to render the texture.
Set `family:=tag36h11` on the detector to recognize it. The supplied AprilTag
scene uses a `0.186` m tag, so set `tag_size:=0.186`.
[AprilTag simulation walkthrough](docs/lab-simulation.md#apriltag-simulation)

## Launch

The combined bringup starts the camera and detector together. It accepts the
camera launch arguments and the detector options shown below.
[Camera launch arguments](../flexible_drones_camera/README.md#nodes)

```bash
# Camera + ArUco detector, markers expressed in map frame
ros2 launch flexible_drones_markers bringup_markers.launch.py \
  target_frame:=map marker_length:=0.10 dictionary:=DICT_5X5_50
```

### Gazebo marker scenes

With a Gazebo world already running, spawn the default scene. Replace
`my_world` with the name of your running world. [Default marker scene](config/gazebo_markers.yaml)

```bash
ros2 launch flexible_drones_markers spawn_markers.launch.py world:=my_world
```

Use another scene without changing the launch file:

```bash
ros2 launch flexible_drones_markers spawn_markers.launch.py \
  config_file:=/absolute/path/to/my_markers.yaml world:=my_world
```

Each marker has a model-safe semantic `name`, encoded numeric `id`, dictionary,
physical `size`, and `pose: [x, y, z, roll, pitch, yaw]`. Shared values belong
under `defaults` and any marker can override them. Set `enabled: false` to
keep a marker in the scene file without spawning it. Marker poses are also
published as static TF frames under `map` by default; use
`publish_tf:=false` or `parent_frame:=odom` as needed.

The configured `size` is the side length of the encoded black square, excluding
the white backing. Match it to `marker_length` for ArUco or `tag_size` for
AprilTag. Both use the same scene format. [AprilTag scene](config/gazebo_apriltags.yaml)

ArUco and AprilTag codes encode numeric IDs. The `name` supplies the
human-readable label and identifies the Gazebo model and TF frame.

For the simulated PiHawk and FlexBE search walkthrough, see the
[CHRISLab simulation demo](docs/lab-simulation.md).

## Record and Replay a Marker Run

Record an already-running drone camera and detector (default namespace `px5`):

```bash
ros2 launch flexible_drones_markers record_markers.launch.py
```

For Gazebo, use simulation timestamps:

```bash
ros2 launch flexible_drones_markers record_markers.launch.py \
  drone:=px5 use_sim_time:=true
```

Press Ctrl+C to finish and flush the bag. The output directory must not already
exist. By default, bags go into `~/.ros/px5_run_1`, `~/.ros/px5_run_2`, etc.,
using the first unused run number for the drone namespace. Override with
`output:=/path/to/new_bag`. Use `drone:=px4` for another
vehicle, or `drone:=camera` for the default physical camera bringup namespace.

The recorder selects `/px5/image_raw`, `/px5/image_raw/compressed`,
`/px5/camera_info`, `/px5/marker/id`, `/px5/marker/pose`, `/tf`, `/tf_static`, and
`/clock`. It discovers publishers that start later; topics without publishers
produce no recorded messages. Both image transports are selected so physical
compressed cameras and simulated raw cameras work without changing the recorder.
It records all global TF messages, including drone motion and marker transforms.
Static TF uses transient-local QoS to capture transforms published before the
recorder starts; other topics use rosbag2 automatic QoS matching.

Add remapped TF topics or other telemetry with, for example,
`extra_topics:="/px5/tf /px5/tf_static /px5/odom"`. For a remapped static TF topic,
add its transient-local QoS entry to [record_markers_qos.yaml](config/record_markers_qos.yaml) before
building. The launch starts only the recorder, not the camera or detector.

Inspect and replay the bag:

```bash
ros2 bag info ~/.ros/px5_run_1
ros2 bag play ~/.ros/px5_run_1 --clock
```

Stop live camera, detector, and TF publishers before replaying the recorded run.
Set RViz and other replay consumers to `use_sim_time:=true`. For reprocessing
images with a new detector, exclude the old detections and marker TFs; because
marker and drone transforms share `/tf`, filtering marker TFs requires a separate
TF filter. Save the detector settings used for the run (especially dictionary,
marker length, and target frame) alongside the bag; rosbag records topic messages,
not node parameters.
