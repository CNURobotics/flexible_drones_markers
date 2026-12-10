# ArduCam Debugging Guide

This procedure is for the drone-mounted Raspberry Pi 5 running Ubuntu 24.04.
Its ArduCam connects directly by CSI ribbon. The Pi boots from the drone battery
and regulator, and the camera node is started manually over SSH. The repository
does not identify the ArduCam sensor model or pin an I²C address, driver, or
overlay. Record these from the running Pi, ideally on both a failed boot and a
working boot.

If both `pi_camera_node` and a working libcamera enumeration tool fail to find
the camera, investigate below ROS. An empty list can come from sensor probing,
the media pipeline, or the libcamera build. The symptoms alone cannot distinguish
power, cabling, and software causes. Run these checks on a grounded, disarmed
drone. **Save the failed-boot log before restarting anything or reseating the cable.**

## First steps after a failed battery start

1. SSH into the Pi. Open the repository root and activate the same Python
   environment you normally use for the camera node.
2. Save a log while the failure is still present. The capture block runs the
   repository camera-listing script and the available system checks.
   [Save diagnostics before recovery](#save-diagnostics-before-recovery)
3. If an existing camera process holds the device, stop just that process and
   enumerate again. If the sensor is now listed, restart the camera node and
   verify frame delivery. [Camera-only recovery](#try-camera-only-recovery-first)
4. If the sensor is still absent, compare the probe and media graph with a good
   boot. Use a camera driver rebind only if it has been validated for this Pi.
   Otherwise, once an interruption of other services is safe, reboot from SSH
   with the battery still connected. [Warm reboot](#warm-reboot-with-the-battery-connected)

## Enumerate the camera over SSH

Use the same user and Python environment as `pi_camera_node`. From the root of
this repository, run the camera listing script on the Pi. [list_cameras.sh](../tools/list_cameras.sh)

```bash
bash flexible_drones_camera/tools/list_cameras.sh
```

The script reports `Picamera2.global_camera_info()`, tries
`rpicam-hello --list-cameras` or the older `libcamera-hello --list-cameras`,
and lists V4L2 devices. Read the output of each check. A missing optional
utility can make the script return nonzero, and `Detected 0 camera(s)` is a
separate result. The node uses Picamera2 when it can import it and falls back to
OpenCV `VideoCapture` when it cannot. Picamera2 camera indices and Linux
`/dev/videoN` numbers belong to separate numbering schemes.

```bash
if command -v cam >/dev/null; then
  cam -l
fi
if command -v rpicam-hello >/dev/null; then
  rpicam-hello --list-cameras
fi
```

On Ubuntu 24.04, `cam -l` is the standard libcamera check from `libcamera-tools`.
Use `rpicam-hello` when the Raspberry Pi camera applications are already
installed on that image. Either utility needs a libcamera build with a pipeline
handler for the Pi 5 camera. If `cam` and Picamera2 disagree, compare the
executable paths, library builds, and permissions against a known-good boot
before attributing the failure to hardware. [Ubuntu package](https://packages.ubuntu.com/noble/libcamera-tools) · [libcamera enumeration](https://libcamera.org/getting-started.html) · [Raspberry Pi camera tools](https://www.raspberrypi.com/documentation/accessories/camera-software.html)

## Save diagnostics before recovery

Paste this block into Bash over SSH from the repository root. It saves a
timestamped text file in your home directory even when optional tools or device
nodes are missing. Run it again after recovery, and note which boot was a battery
cold start and which was a warm reboot. Keep the terminal error from the camera
application with the corresponding log.

```bash
(
  set +e
  umask 077
  log_file=$(mktemp "$HOME/camera-diag-$(date +%Y%m%dT%H%M%S%z)-XXXXXX.txt") || exit 1
  sudo -v
  {
    printf '\n=== Host, kernel, and boot ===\n'
    date --iso-8601=seconds
    uname -a
    uptime -s
    cat /proc/sys/kernel/random/boot_id
    cat /etc/os-release

    printf '\n=== Kernel camera and power messages ===\n'
    sudo -n dmesg | grep -Ei 'camera|imx|ov[0-9]|arducam|unicam|csi|i2c|rp1-cfe|under.?voltage|brown.?out'

    printf '\n=== Camera enumeration ===\n'
    for tool in python3 cam rpicam-hello libcamera-hello v4l2-ctl media-ctl; do
      if path=$(command -v "$tool" 2>/dev/null); then
        printf '%s: %s\n' "$tool" "$path"
      else
        printf '%s: not found\n' "$tool"
      fi
    done
    dpkg-query -W 'libcamera*' 'rpicam*' 'python3-picamera2'
    timeout -k 2s 15s bash flexible_drones_camera/tools/list_cameras.sh
    if command -v cam >/dev/null; then
      timeout -k 2s 15s cam -l
    fi

    printf '\n=== Video devices and media topology ===\n'
    ls -l /dev/video* /dev/media*
    ls -l /dev/v4l-subdev*
    if command -v media-ctl >/dev/null; then
      for media in /dev/media*; do
        [ -c "$media" ] || continue
        printf '\n%s\n' "$media"
        timeout -k 2s 10s media-ctl -d "$media" -p
      done
    fi

    printf '\n=== I2C devices and bound drivers ===\n'
    for dev in /sys/bus/i2c/devices/[0-9]*-????; do
      [ -r "$dev/name" ] || continue
      printf '\n%s: ' "${dev##*/}"
      cat "$dev/name"
      if [ -L "$dev/driver" ]; then
        readlink -f "$dev/driver"
      else
        printf 'No driver bound\n'
      fi
      if [ -r "$dev/of_node/compatible" ]; then
        tr '\0' '\n' < "$dev/of_node/compatible"
        readlink -f "$dev/of_node"
      fi
    done
    lsmod

    printf '\n=== Boot configuration ===\n'
    cat /boot/firmware/config.txt
  } 2>&1 | tee "$log_file"
  printf '\nSaved %s\n' "$log_file"
)
```

If the filtered kernel messages omit useful context, save the full kernel
journal for this boot with `sudo journalctl -k -b --no-pager` while it is still
available. For extra userspace detail, run `LIBCAMERA_LOG_LEVELS='*:DEBUG' cam -l`
if `cam` is installed. If `config.txt` has `include` lines, save the relevant
included files alongside the log.

| What you see | What to check next |
|---|---|
| Sensor probe fails, chip ID read fails, or the I²C transfer times out | The kernel tried to initialize a sensor. Check the first error, the sensor name, whether the overlay matches the module and connector, and the ribbon and power state. A chip ID mismatch can also indicate the wrong sensor driver. |
| I²C error `-5` (`EIO`) or a missing ACK | `EIO` is a generic I/O error. A missing ACK means the target failed to acknowledge the transfer. Compare the same message across boots and check sensor power, cable seating, and overlay selection. |
| `rp1-cfe` fails to initialize or the media graph lacks the sensor | On Pi 5, check the RP1 Camera Front End and the earlier sensor messages. A failed sensor probe can leave the graph incomplete. If the sensor bound successfully, investigate the CSI endpoint and media graph next. `unicam` is more relevant to older Pis. |
| Expected `/dev/media*` or capture nodes are missing | Compare with the working boot to find which nodes belong to this camera. ISP and codec devices can appear even when the CSI sensor is absent. A populated media graph with an empty libcamera list also warrants checking the installed libcamera pipeline and permissions. |
| No matching sensor entry, or duplicate or conflicting overlays | A missing overlay can leave the kernel without a sensor to probe. A wrong overlay can describe the wrong sensor, port, or I²C address. Duplicate entries can compete for the same endpoint. Read `/boot/firmware/config.txt`, its included files, and active board sections such as `[pi5]` and `[all]`. Check `camera_auto_detect` and `dtoverlay` against the exact sensor and CSI port (`CAM0` or `CAM1`), and compare the resulting sysfs device-tree path with a good boot. |

[Linux I²C fault codes](https://docs.kernel.org/i2c/fault-codes.html) · [Raspberry Pi camera overlays](https://www.raspberrypi.com/documentation/accessories/camera-software.html#driver-configuration) · [Raspberry Pi boot configuration](https://www.raspberrypi.com/documentation/computers/config_txt.html)

## Try camera-only recovery first

1. After saving the log, stop only the SSH-launched camera process and any other
   process that owns that camera, such as a capture preview. Use the original
   terminal or service to stop it cleanly. If available, `sudo fuser -v
   /dev/video* /dev/media* /dev/v4l-subdev*` can help identify owners. Map the
   device nodes to the camera with `media-ctl -p` before stopping a process.
2. Rerun the enumeration script in a fresh process. If the camera is visible,
   restart only `pi_camera_node` with the original launch arguments and confirm
   that it publishes frames. This reopens the userspace pipeline. If enumeration
   still fails, inspect the sensor driver and media graph before deciding whether
   a kernel-level recovery is appropriate.

For the default camera namespace and compressed transport, confirm receipt of
one image header from a second SSH terminal. Source the same ROS environment
and change the topic to match your launch arguments if needed.

```bash
timeout 10s ros2 topic echo /camera/image_raw/compressed \
  sensor_msgs/msg/CompressedImage --once --field header --qos-reliability best_effort
```

### Experimental sensor driver reprobe

**Validate on the bench before using this on the drone.** The exact ArduCam and
Ubuntu kernel build have not been validated for hot rebind. A reported `rp1-cfe`
double-free during sensor-driver reload makes this dependent on the installed
kernel. Use `uname -r` to identify the installed build and check its source or
distribution changelog for the applicable fix. Confirm the sequence on the exact
sensor and kernel with other camera users stopped. If you cannot establish that,
use the warm reboot procedure below. [RP1 CFE kernel patch discussion](https://lkml.iu.edu/hypermail/linux/kernel/2602.1/03814.html)

Use `media-ctl -d /dev/mediaN -p` with the actual media node on a working boot
to identify the sensor entity. Match it to the I²C device ID, `name`, device-tree
`compatible`, and `driver` link in the diagnostic log. Use the current boot's
device ID because logical bus numbers can change. If the I²C device exists but
has no `driver` link, a probe may have failed. In that case, use the driver name
recorded for that sensor on a working boot. If the device entry is absent or the
identity is unclear, stop there. [Linux I²C sysfs layout](https://docs.kernel.org/i2c/i2c-sysfs.html)

After that validation, this procedure targets one device. It reprobes an
unbound sensor directly or unbinds a bound sensor first. A rebind calls back
into the driver and may reinitialize the sensor, depending on the driver and
its power controls.

```bash
(
  set -euo pipefail
  read -r -p 'Confirmed I2C sensor device ID from this boot: ' sensor_id
  [[ $sensor_id =~ ^[0-9]+-[0-9a-f]{4}$ ]] || exit 1
  sensor_dev="/sys/bus/i2c/devices/$sensor_id"
  cat "$sensor_dev/name"

  bound=false
  if [[ -L "$sensor_dev/driver" ]]; then
    driver_dir=$(readlink -f "$sensor_dev/driver")
    bound=true
  else
    read -r -p 'Confirmed driver name from the working boot: ' driver_name
    [[ $driver_name =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*$ ]] || exit 1
    driver_dir="/sys/bus/i2c/drivers/$driver_name"
  fi
  [[ $driver_dir == /sys/bus/i2c/drivers/* && -e "$driver_dir/bind" ]] || exit 1
  printf 'Reprobe %s with %s\n' "$sensor_id" "$driver_dir"
  sudo -v
  if [[ $bound == true ]]; then
    [[ -e "$driver_dir/unbind" ]] || exit 1
    printf '%s\n' "$sensor_id" | sudo tee "$driver_dir/unbind" >/dev/null
  fi
  printf '%s\n' "$sensor_id" | sudo tee "$driver_dir/bind" >/dev/null
  [[ -L "$sensor_dev/driver" && $(readlink -f "$sensor_dev/driver") == "$driver_dir" ]]
  printf 'Bound %s to %s\n' "$sensor_id" "$driver_dir"
)
```

Check the fresh kernel messages and media topology, then rerun enumeration.
Treat it as recovery only after a fresh camera process captures frames. If the
sensor binds but the graph stays incomplete, CFE reinitialization needs its own
kernel-specific bench test and may affect other cameras. A sensor module reload
is a broader experiment. Check the sensor driver's `module` symlink and inspect
the module with `modinfo` and `lsmod`. Built-in drivers cannot be reloaded, and
unloading a shared module affects all devices using it. Avoid resetting the
I²C bus or unloading unrelated drivers. [Linux driver binding implementation](https://github.com/torvalds/linux/blob/master/drivers/base/bus.c)

## Warm reboot with the battery connected

Once the failed-boot log is saved and it is safe to interrupt the other robotics
software, leave the drone battery connected and run:

```bash
sudo reboot
```

Reconnect over SSH, reactivate the same Python environment, and rerun
`bash flexible_drones_camera/tools/list_cameras.sh` from the repository root.
Capture a second log. Detection after a warm reboot following a failed battery
cold start is evidence consistent with power sequencing or sensor
initialization timing. The reboot also reprobes drivers, so this comparison
does not establish a root cause.

## Isolate power and the CSI connection

- On the bench, repeat cold boots with a known-good Pi 5 supply, such as the
  official 27 W USB-C supply, with the drone's regulator disconnected from the
  Pi. Keep the CSI port, cable, OS, and boot configuration the same for this
  comparison. [Pi 5 power guidance](https://www.raspberrypi.com/products/raspberry-pi-5/)
- If failures cluster on battery power, check regulator 5 V capacity and startup
  ramp, voltage at the Pi under startup load, transient dips, and sensor power
  sequencing. Check whether noise from the motor controllers, radio, or other
  loads correlates with the failure. A brief dip may leave no undervoltage log.
- Shut down and disconnect power before handling the CSI ribbon. Verify the
  correct Pi 5 ribbon and contact orientation at both ends, secure both latches,
  and check for strain, loose seating, or damage. Compare with a known-good
  cable before changing ports or overlays. [Raspberry Pi camera hardware](https://www.raspberrypi.com/documentation/accessories/camera.html)
