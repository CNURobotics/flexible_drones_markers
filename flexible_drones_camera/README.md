# Flexible Drones Camera

`pi_camera_node` runs on the drone's Raspberry Pi and publishes images and
camera calibration information over Wi-Fi. It sends JPEG-compressed frames by
default to reduce bandwidth use on the shared wireless link.

On a workstation connected to the main network,
`compressed_image_republisher_node` decodes the incoming frames and republishes
them as raw ROS 2 images for tools such as RViz and the camera calibrator. The
camera node also supports OpenCV-compatible capture devices.

## Image conversion

The camera and republisher use NumPy and OpenCV directly. Both publish raw
images as `bgr8` and reject other output encodings at startup. The republisher
decodes JPEG and PNG to BGR before optional rectification. Compressed depth
images are unsupported. The camera accepts `jpg`, `jpeg` and `png` for
`compressed_format` and rejects other values at startup. If capture or
encoding fails, the camera logs the error and retries on the next frame.

These paths no longer load `cv_bridge`. Use compatible builds of NumPy and
OpenCV in the Python environment running the nodes. The conversion tests
pass with NumPy 1.26 and OpenCV 4.6, and with NumPy 2.5 and OpenCV 5.0.

## Build

Follow the [workspace installation guide](../README.md#install-from-source) for
the ROS 2 prerequisites and dependency setup. For a camera-only install, run
the following from the workspace root after cloning this repository into
`src/flexible_drones_markers`.

```bash
rosdep install --from-paths src/flexible_drones_markers/flexible_drones_camera --ignore-src -y
colcon build --symlink-install --packages-up-to flexible_drones_camera
source install/setup.bash
```

### Optional Picamera2 backend

On Raspberry Pi OS, install Picamera2 with the matching system libcamera
bindings. Verify that the Python environment running the camera node can
import it. This backend is installed separately from rosdep.
[Raspberry Pi camera software installation](https://www.raspberrypi.com/documentation/accessories/camera-software.html)

```bash
sudo apt install python3-picamera2
python3 -c 'from picamera2 import Picamera2'
```

For the lab's Pi 5 running Ubuntu 24.04, verify that Picamera2 can import
and enumerate the sensor in the camera node's Python environment.

The node uses OpenCV `VideoCapture` when Picamera2 is unavailable. An example
parameter file is included. [camera.yaml](config/camera.yaml)

## Launch

```bash
# Camera only (publishes /camera/image_raw/compressed by default)
ros2 launch flexible_drones_camera bringup_camera.launch.py

# Named vehicle: /px5/image_raw/compressed, /px5/camera_info, and
# /px5/set_camera_info
ros2 launch flexible_drones_camera bringup_camera.launch.py camera_namespace:=px5
```

## Nodes

### `pi_camera_node`

Captures frames from a Raspberry Pi camera (via `picamera2`) or an OpenCV-
compatible device and publishes compressed images by default. A **sensor gate**
lets any ROS 2 publisher pause or resume image capture and publishing while the
node runs.

| Topic | Type | Direction |
|---|---|---|
| `camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | publish |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | publish |
| `camera/sensor_gate` | `std_msgs/Bool` | subscribe |
| `camera/set_camera_info` | `sensor_msgs/srv/SetCameraInfo` | service |

The table lists common launch arguments and node parameters.

| Parameter | Default | Description |
|---|---|---|
| `camera_namespace` | `camera` | Prefix for camera topics and services |
| `image_topic` | `image_raw` | Base output topic, relative to `camera_namespace` |
| `camera_info_topic` | `camera_info` | Camera info topic, relative to `camera_namespace` |
| `frame_id` | `camera_optical_frame` | TF frame stamped on every image |
| `image_width` | `640` | Capture width (pixels) |
| `image_height` | `480` | Capture height (pixels) |
| `fps` | `30.0` | Capture rate (Hz) |
| `gate_topic` | `sensor_gate` | Bool topic relative to `camera_namespace` |
| `gate_initially_open` | `true` | Gate state at startup |
| `camera_index` | `0` | Camera index for Picamera2 or the OpenCV fallback |
| `encoding` | `bgr8` | Only `bgr8` is supported |
| `publish_compressed` | `true` | Append `/compressed` and publish compressed images |
| `compressed_format` | `jpg` | Compressed image format |
| `jpeg_quality` | `80` | JPEG quality, 1 to 100 |
| `image_reliability` | `best_effort` | Image and camera info QoS reliability |
| `camera_name` | empty | YAML camera name; defaults to `camera_namespace` |
| `camera_info_url` | `~/.ros/camera_info/camera.yaml` | Calibration YAML loaded at startup and updated by the service |

### `compressed_image_republisher_node`

Decodes `sensor_msgs/CompressedImage` and republishes `sensor_msgs/Image` for
tools such as RViz2 when image transport republishing has QoS incompatibilities.
By default it uses best-effort QoS for both input and output with depth 1,
keeps only the newest compressed frame, and
publishes raw output only when a new compressed image is available.  Run it on
the machine running RViz2 when possible, so raw images do not cross the radio
link.

```bash
ros2 launch flexible_drones_camera republish_compressed.launch.py
```

The republisher currently uses the CPU for both image decoding and rectification.

| Parameter | Default | Description |
|---|---|---|
| `compressed_topic` | `camera/image_raw/compressed` | Compressed image input topic |
| `raw_topic` | `camera/image_raw` | Decoded image output topic |
| `encoding` | `bgr8` | Decoded and rectified output supports only `bgr8` |
| `input_reliability` | `best_effort` | QoS reliability for compressed images and input `CameraInfo` |
| `output_reliability` | `best_effort` | QoS reliability for decoded images and the rectified image and `CameraInfo` outputs |
| `qos_depth` | `1` | Queue depth for compressed image input and all outputs. Input `CameraInfo` uses depth 32 |
| `rectify` | `false` | Also publish rectified images and their matching `CameraInfo` |
| `camera_info_topic` | empty | Original `CameraInfo` input. Empty uses `camera_info` beside the compressed image base topic |
| `rectified_image_topic` | empty | Rectified image output. Empty uses `rectified/image_rect` beside `raw_topic` |
| `rectified_camera_info_topic` | empty | Rectified `CameraInfo` output. Empty uses `camera_info` beside `rectified_image_topic` |
| `camera_info_timeout` | `0.03` | Maximum seconds to wait for matching `CameraInfo` after publishing the decoded frame |
| `delay_ema_alpha` | `0.1` | Weight of the newest delay sample in the exponential moving average |
| `stats_log_period` | `10.0` | Seconds between republisher statistics logs |

Camera images, camera info, and republished raw images use best-effort, volatile
QoS with depth 1 by default. Configure downstream image subscribers, including
RViz2 displays, for **Best Effort** reliability. Sensor-gate commands and
calibration services use reliable QoS.

#### Optional rectification

Set `rectify:=true` on the workstation. The Pi sends the original `CameraInfo`
from its local calibration file alongside the compressed image stream. The
republisher continues publishing decoded images on `camera/image_raw` and adds
the rectified image and its zero-distortion `CameraInfo` on
`camera/rectified/image_rect` and `camera/rectified/camera_info`.

```bash
ros2 launch flexible_drones_camera republish_compressed.launch.py rectify:=true
```

With `compressed_topic:=/px5/image_raw/compressed` and
`raw_topic:=/px5/image_raw`, the rectified topics default to `/px5/rectified/`.

The republisher matches `CameraInfo` by image timestamp and optical frame.
A missing match or unusable calibration skips just the rectified output.
Rectification supports full-frame, unbinned monocular images with
`plumb_bob`, `rational_polynomial`, or `equidistant` calibration. Consumers of the
rectified image should use its matching `CameraInfo` topic.
[Configure marker detectors for raw or rectified images](../flexible_drones_markers/README.md#raw-and-rectified-detector-inputs)

## Camera mounting TF

The camera node publishes two static transforms at startup, independently of
whether the sensor gate is open:

```text
drone_frame_id -> camera_link_frame -> frame_id
```

| Parameter | Default | Meaning |
|---|---|---|
| `publish_static_tf` | `true` | Publish both static transforms; disable if another node owns them |
| `drone_frame_id` | empty | Parent frame; uses node namespace (e.g. `px5`), or `base_link` when unnamespaced |
| `camera_link_frame` | `camera_link` | Camera mounting frame |
| `camera_x`, `camera_y`, `camera_z` | `0.0`, `0.0`, `-0.1` | Mount translation in metres, in the parent frame |
| `camera_roll`, `camera_pitch`, `camera_yaw` | `0.0`, `1.5707963267948966`, `0.0` | Mount fixed-axis RPY in radians |
| `frame_id` | `camera_optical_frame` | Optical child frame, also stamped on images and camera info |

The optical transform has zero translation and roll/yaw of `-pi/2`, pitch zero,
equivalent to the following command (do not run it alongside the node's TF):

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --yaw -1.5708 --pitch 0 --roll -1.5708 \
  --frame-id camera_link --child-frame-id camera_optical_frame
```

For a drone whose TF link is named `px5`:

```bash
ros2 launch flexible_drones_camera bringup_camera.launch.py \
  camera_namespace:=px5 drone_frame_id:=px5
```

The combined marker bringup accepts these arguments too.
[Combined marker bringup](../flexible_drones_markers/README.md#launch)

Restart the camera node after changing the mounting transform so it reads the
new parameters at startup.
TF frame names are not automatically prefixed by the ROS namespace. For multiple
drones, use unique child frames, for example `camera_link_frame:=px5/camera_link`
and `frame_id:=px5/camera_optical_frame`. With the default `camera_namespace:=camera`,
set `drone_frame_id` explicitly to the drone's actual TF link.

Static TF uses the standard reliable, transient-local `/tf_static` QoS so late
subscribers receive both transforms. Images retain best-effort QoS. The drone's
pose in `map`/`odom` must come from its localization or state-estimation node.

## Camera Calibration with Compressed Transport

Install the calibration tool on the workstation using the package for your
sourced ROS distribution.

```bash
sudo apt install "ros-${ROS_DISTRO}-camera-calibration"
```

Keep the camera node on the Pi in its default compressed mode. Run the
compressed-to-raw republisher on the calibration workstation so raw images do
not cross the network.

On the Pi (replace `camera` with a vehicle name such as `px5` if needed):

```bash
ros2 launch flexible_drones_camera bringup_camera.launch.py
```

On the calibration workstation, configure Fast DDS shared memory as described
below before starting the local image tools. Then, in a second terminal:

```bash
ros2 launch flexible_drones_camera republish_compressed.launch.py \
  compressed_topic:=/camera/image_raw/compressed \
  raw_topic:=/camera/image_raw
```

Then run the calibrator in a third terminal on the workstation:

```bash
ros2 run camera_calibration cameracalibrator \
  --size 8x6 \
  --square 0.054 \
  --no-service-check \
  --ros-args \
  --remap image:=/camera/image_raw \
  --remap camera:=/camera
```

The calibrator receives raw images from the local republisher. When you commit
the calibration, it calls `/camera/set_camera_info` on the Pi, which saves the
result to `~/.ros/camera_info/camera.yaml` on the Pi. Restarting the camera node
loads that file automatically. When calibration is missing or its resolution
differs from the captured frames, the camera publishes uncalibrated `CameraInfo`
with the actual frame dimensions and `K[0]` set to zero. Calibrate using the
decoded raw topic. Stop the workstation republisher after calibration unless
another image consumer needs it.

For a namespaced camera such as `px5`, use the corresponding names in the two
workstation commands:

```bash
ros2 launch flexible_drones_camera republish_compressed.launch.py \
  compressed_topic:=/px5/image_raw/compressed raw_topic:=/px5/image_raw

ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.054 \
  --no-service-check \
  --ros-args --remap image:=/px5/image_raw --remap camera:=/px5
```

`--no-service-check` avoids Kilted's one-second startup timeout, which is often
too short for a new DDS participant to discover a service on another machine.
It does not disable saving: the calibrator still calls `set_camera_info` when
you select **Commit** after calibration.

### Fast DDS shared memory for local raw images

For `rmw_fastrtps_cpp`, configure enough shared memory for raw images on the
workstation. Fast DDS 3.2 documents a default segment size of 512 KiB; a single
640×480 BGR image contains 900 KiB of pixel data before message overhead.
An undersized segment can lose data even when the republisher's `published`
count looks healthy. This is a troubleshooting step for raw images freezing
while compressed images remain smooth, not confirmation of the cause of every
freeze. See the [Fast DDS shared-memory documentation](https://fast-dds.docs.eprosima.com/en/3.2.x/fastdds/transport/shared_memory/shared_memory.html).

In the workstation's Fast DDS XML profile, set the SHM transport segment size
to 16 MiB. Use the profile already selected by your workspace setup script, or
create one in a persistent location such as
`$WORKSPACE_ROOT/config/fastdds_profile.xml`. Its SHM descriptor should be:

```xml
<transport_descriptor>
  <transport_id>shm_local</transport_id>
  <type>SHM</type>
  <segment_size>16777216</segment_size>
</transport_descriptor>
```

Keep the existing UDP transport, interface allowlist, and participant settings.
The participant's `userTransports` must include `shm_local`. If a setup script
regenerates the profile, also add the segment size to its source template so it
survives regeneration. Larger images or more concurrent streams may need a
larger segment.

Use the same profile in **every terminal launching local image tools**:
republisher, calibrator, RViz2, and `ros2 topic hz`. Run these exports after
sourcing the ROS/workspace setup and before starting the process:

```bash
export WORKSPACE_ROOT="$HOME/your_workspace"
export FASTDDS_DEFAULT_PROFILES_FILE="$WORKSPACE_ROOT/config/fastdds_profile.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
```

Environment variables apply only to processes subsequently launched from that
shell; exporting them in the republisher terminal does not configure other
terminals or already-running nodes. Restart the local image tools after changing
the profile. Launching all tools from a common configured parent shell also
works. Use a persistent profile for routine operation, not the temporary
`/tmp/fastdds_camera_large_shm.xml` diagnostic copy.

The **republisher is the critical process** for this size adjustment because it
allocates the shared-memory segment used to send raw frames. Receivers do not
need an identical segment size just to read those frames, but using the same
profile throughout the workstation keeps transport configuration consistent.
The remote Pi publishing compressed images does not need this workstation
profile for local raw-image delivery; retain its own interface configuration.
This transport setting does not change topic QoS: keep Best Effort reliability
on the image publishers and subscribers.

## Sensor Gate

Publish `false` to pause capture and publishing, or `true` to resume. The
default gate topic is `/camera/sensor_gate`.

```bash
ros2 topic pub --once /camera/sensor_gate std_msgs/Bool "data: false"
ros2 topic pub --once /camera/sensor_gate std_msgs/Bool "data: true"
```

Use `gate_initially_open` to set the startup state and `gate_topic` to choose a
different topic.

## Camera troubleshooting

If the Raspberry Pi doesn't detect the ArduCam after starting on battery power,
try rebooting the Pi with the battery connected (`sudo reboot`).
