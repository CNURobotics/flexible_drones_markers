^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package flexible_drones_camera
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.0.2 (2026-12-23)
------------------
* Replace ``cv_bridge`` with shared NumPy and OpenCV image conversions.
* Require ``bgr8`` output from the camera and compressed image republisher.
* Preserve frame metadata and sensor orientation when decoding JPEG and PNG
  images. Skip invalid frames and continue processing.

0.0.1 (2026-12-09)
------------------
* Original release
