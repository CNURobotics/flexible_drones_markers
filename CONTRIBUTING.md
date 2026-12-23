# Contributing to Flexible Drones Camera and Markers

## Report a problem

Open an issue with the steps to reproduce the problem, what you expected,
and what happened. Include your ROS 2 distribution, operating system, OpenCV
version, launch arguments, and relevant logs. For image or pose issues, include
the camera backend, image encoding, calibration source, and TF frame names.
Remove private information from logs and recordings before sharing them.

## Develop and test

Follow the [source installation guide](README.md#install-from-source) to set
up a ROS 2 Jazzy workspace. Create a branch for your change. Follow the
[ROS 2 Jazzy coding style](https://docs.ros.org/en/jazzy/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html)
and the package's existing Python conventions. Add regression tests for bug
fixes and update the package README when changing launch arguments, parameters,
topics, or other user-visible behavior.

From the workspace root, build and test both packages together so changes to
the shared camera code are also exercised by the marker detectors.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to flexible_drones_markers
source install/setup.bash
colcon test --packages-select flexible_drones_camera flexible_drones_markers
colcon test-result --verbose
```

The tests include copyright, Flake8, and docstring checks. They run without
camera hardware. Tests for the optional AprilTag backend skip when
`dt-apriltags` is unavailable. For changes affecting that backend, follow the
[AprilTag setup instructions](flexible_drones_markers/README.md#optional-apriltag-detector)
and run `python3 -m pytest -q` from the repository root with the virtual
environment active and the AprilTag workspace sourced.

## Submit a pull request

Keep the change focused. Explain the problem, link any related issue, and
summarize the behavior change. Include test results and identify any hardware
or Gazebo checks you ran. Call out compatibility changes and explain how users
can update existing configurations.

## Contribution license

Any contribution that you make to this repository will
be under the Apache 2 License, as dictated by that
[license](http://www.apache.org/licenses/LICENSE-2.0.html):

~~~
5. Submission of Contributions. Unless You explicitly state otherwise,
   any Contribution intentionally submitted for inclusion in the Work
   by You to the Licensor shall be under the terms and conditions of
   this License, without any additional terms or conditions.
   Notwithstanding the above, nothing herein shall supersede or modify
   the terms of any separate license agreement you may have executed
   with Licensor regarding such Contributions.
~~~
