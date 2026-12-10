#!/usr/bin/env bash
# Copyright 2026 Christopher Newport University
# Licensed under the Apache License, Version 2.0.
# Run on the machine whose connected cameras you want to inspect.

set -u

status=0
printf 'Camera checks on %s\n\n' "$(hostname)"
printf '%s\n' '=== Picamera2 camera indices ==='
if command -v python3 >/dev/null 2>&1; then
    python3 - <<'PY' || status=1
import sys

try:
    from picamera2 import Picamera2
    cameras = Picamera2.global_camera_info()
except Exception as error:
    print(f'Picamera2 check failed: {error}', file=sys.stderr)
    sys.exit(1)

print(f'Detected {len(cameras)} camera(s).')
for index, camera in enumerate(cameras):
    print(f'camera_index:={index}: {camera}')
if len(cameras) < 2:
    print('No second camera is visible to Picamera2; camera_index:=1 is unavailable.')
PY
else
    printf '%s\n' 'python3 is not installed.'
    status=1
fi

printf '\n%s\n' '=== rpicam camera list ==='
if command -v rpicam-hello >/dev/null 2>&1; then
    rpicam-hello --list-cameras || status=1
elif command -v libcamera-hello >/dev/null 2>&1; then
    libcamera-hello --list-cameras || status=1
else
    printf '%s\n' 'Neither rpicam-hello nor libcamera-hello is installed.'
    status=1
fi

printf '\n%s\n' '=== Video devices (includes possible USB cameras) ==='
if command -v v4l2-ctl >/dev/null 2>&1; then
    v4l2-ctl --list-devices || status=1
else
    printf '%s\n' 'v4l2-ctl is not installed; listing device paths only.'
    shopt -s nullglob
    devices=(/dev/video*)
    if ((${#devices[@]})); then
        printf '%s\n' "${devices[@]}"
    else
        printf '%s\n' 'No /dev/video* devices found.'
    fi
fi
printf '%s\n' 'Video device numbers are separate from Picamera2 indices; some are ISP/codec devices.'
exit "$status"
