^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package flexible_drones_markers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.0.2 (2026-12-23)
------------------
* Use the camera package instead of ``cv_bridge`` for ArUco and AprilTag
  image conversion. Both detectors accept raw ``bgr8``, ``rgb8`` and ``mono8``
  images and compressed JPEG and PNG images.
* Accept flat and column-shaped ArUco marker IDs from OpenCV 4 and 5.
* Forward AprilTag ``family`` and ``tag_size`` through ``bringup_markers.launch.py``.

0.0.1 (2026-12-09)
------------------
* Original release
