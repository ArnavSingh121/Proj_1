#!/usr/bin/env bash
# Shows what the camera sees, at the rate it arrives, live or from a recording being replayed: its color
# image with the depth image below (tools/camera_view.py), in a tall window that fits beside RTAB-Map's
# viewer, which shows only the frames it keeps for the map.
# Usage: ./tools/view_camera.sh [zed|sim]   (make view-camera)
#   zed: the ZED's topics, from make jetson, make zed-usb, make replay-flight, laptop/replay_map.sh or
#        `ros2 bag play` of a ZED recording;  sim: the simulated camera (make bridge)
# It uses the ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY of the terminal, which must match the camera's.
# ROS_OVERLAY=path/to/setup.bash also sources an extra workspace, as in sim/bridge.sh.
set -eo pipefail  # not -u: the ROS setup script reads unset variables

CAMERA="${1:-zed}"
case "$CAMERA" in zed | sim) ;; *) echo "error: camera '$CAMERA': use zed or sim" >&2; exit 1 ;; esac
HERE="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
if [ -n "${ROS_OVERLAY:-}" ]; then source "$ROS_OVERLAY"; fi
# Shared memory for the camera images, as the camera scripts use (sim/fastdds.xml): over UDP they arrive
# at a few Hz. A profile you set yourself is kept.
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$(cd "$HERE/../sim" && pwd)/fastdds.xml}"
# The system OpenCV breaks if a NumPy 2 in ~/.local is picked up.
export PYTHONNOUSERSITE=1
exec python3 "$HERE/camera_view.py" --ros-args -p camera:="$CAMERA"
