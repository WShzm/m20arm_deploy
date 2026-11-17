#!/usr/bin/env bash
set -eo pipefail

ROS_DISTRO="${ROS_DISTRO:-humble}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

# One launcher owns all three cameras. flock is released automatically when
# this process exits, including an unclean terminal disconnect.
LOCK_FILE="${M20_REALSENSE_LOCK_FILE:-/tmp/m20-realsense-triple.lock}"
exec 9>"$LOCK_FILE"
flock -n 9 || {
  echo "A triple-camera launcher is already running (lock: $LOCK_FILE)." >&2
  exit 1
}

# Known cameras from the existing dual-camera setup:
#   camera1 = global, camera2 = wrist. Set FRONT_CAMERA_SERIAL before launch.
GLOBAL_CAMERA_SERIAL="${GLOBAL_CAMERA_SERIAL:-239722072098}"
WRIST_CAMERA_SERIAL="${WRIST_CAMERA_SERIAL:-339222072324}"
FRONT_CAMERA_SERIAL="${FRONT_CAMERA_SERIAL:-}"
# OpenPI consumes only color and resizes it to 224x224. Keeping depth/alignment
# running for three cameras wastes USB and CPU bandwidth without serving policy.
COLOR_PROFILE="${OPENPI_REALSENSE_COLOR_PROFILE:-640x480x30}"

if [[ -z "$FRONT_CAMERA_SERIAL" ]]; then
  echo "FRONT_CAMERA_SERIAL is required." >&2
  echo "Run: rs-enumerate-devices -s" >&2
  echo "Then: export FRONT_CAMERA_SERIAL=<serial>" >&2
  exit 2
fi

pids=()
cleanup() {
  for pid in "${pids[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

ros2 launch realsense2_camera rs_launch.py \
  serial_no:="_${GLOBAL_CAMERA_SERIAL}" \
  camera_namespace:=camera1 camera_name:=camera1 \
  enable_depth:=false align_depth.enable:=false \
  rgb_camera.color_profile:="$COLOR_PROFILE" &
pids+=("$!")

ros2 launch realsense2_camera rs_launch.py \
  serial_no:="_${WRIST_CAMERA_SERIAL}" \
  camera_namespace:=camera2 camera_name:=camera2 \
  enable_depth:=false align_depth.enable:=false \
  rgb_camera.color_profile:="$COLOR_PROFILE" &
pids+=("$!")

ros2 launch realsense2_camera rs_launch.py \
  serial_no:="_${FRONT_CAMERA_SERIAL}" \
  camera_namespace:=camera3 camera_name:=camera3 \
  enable_depth:=false align_depth.enable:=false \
  rgb_camera.color_profile:="$COLOR_PROFILE" &
pids+=("$!")

echo "RealSense topics expected by OpenPI:"
echo "  global: /camera1/camera1/color/image_raw"
echo "  wrist:  /camera2/camera2/color/image_raw"
echo "  front:  /camera3/camera3/color/image_raw"

# Restarting the systemd unit after any one camera exits is safer than leaving
# a partial camera set alive; cleanup terminates the remaining two.
wait -n "${pids[@]}"
