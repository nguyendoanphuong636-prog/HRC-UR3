#!/usr/bin/env bash
# Run from any directory; checks only, does not install or start cameras.
# Allow unset variables while sourcing ROS setup.
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/jazzy/setup.bash || exit 1
source "$ws/install/setup.bash" || exit 1
printf 'Workspace: %s\n' "$ws"
git -C "$ws" status --short --branch
printf '\nInstalled executables:\n'
for pkg in kinect_v2_ros2_driver ur3_human_fusion ur3_human_visualization; do
  ros2 pkg executables "$pkg"
done
printf '\nROS smoke check:\n'
timeout 15s ros2 topic list -t --no-daemon
printf '\nModel candidates:\n'
for p in "$ws/models/pose_landmarker_lite.task" "$HOME/ur3_hri_ws/models/pose_landmarker_lite.task"; do
  if [[ -s "$p" ]]; then ls -lh "$p"; fi
done
printf '\nPython candidates (each must import ROS, MediaPipe and project modules):\n'
for py in "$ws/.venv-mediapipe/bin/python" "$HOME/ur3_hri_ws/.venv-mediapipe/bin/python" /usr/bin/python3; do
  if [[ -x "$py" ]]; then
    printf '\n%s\n' "$py"
    "$py" -c 'import rclpy, numpy, cv2, mediapipe; import ur3_pose_tracking_2d.pose_node, ur3_pose_tracking_3d.node; assert hasattr(mediapipe, "tasks"); print("IMPORTS OK")'
  fi
done
printf '\nExisting relevant processes (review before live launch):\n'
pgrep -af '[k]inect_publisher|[p]ose_node|[d]emo_human|[f]usion_node|[h]uman_skeleton_visualizer' || true
printf '\nUSB devices (Kinect not connected tonight is expected):\n'
command -v lsusb >/dev/null && lsusb
printf '\nUSBFS memory (MB):\n'
cat /sys/module/usbcore/parameters/usbfs_memory_mb 2>/dev/null || true
printf '\nReview all output: final script exit is not an overall PASS.\n'
