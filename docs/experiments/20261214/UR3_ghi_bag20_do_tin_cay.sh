#!/usr/bin/env bash
# Record one occlusion cycle with 2D landmark probabilities for each camera.
set -u
set -o pipefail

report_dir="${UR3_REPORT_DIR:-$HOME/ur3_experiment_data/bao_cao_20261214}"
topics=()
for camera in front back; do
  prefix="/kinect_${camera}"
  topics+=(
    "$prefix/depth_rect/image_raw"
    "$prefix/depth_rect/camera_info"
    "$prefix/pose2d/overlay"
    "$prefix/pose2d/landmarks_json"
    "$prefix/human_skeleton_depth"
  )
done

if ! command -v ros2 >/dev/null; then
  printf '%s\n' 'Chưa thấy ROS 2 trong terminal. Hãy source ROS Jazzy và workspace.' >&2
  exit 1
fi

if ! available_topics=$(ros2 topic list); then
  printf '%s\n' 'Không đọc được danh sách topic ROS 2.' >&2
  exit 1
fi
missing=()
for topic in "${topics[@]}"; do
  if ! grep -Fxq -- "$topic" <<< "$available_topics"; then
    missing+=("$topic")
  fi
done
if (("${#missing[@]}" > 0)); then
  printf '%s\n' 'Chưa đủ topic để ghi bag 20:' "${missing[@]}" >&2
  exit 1
fi

mkdir -p "$report_dir" || exit 1
bag="$report_dir/20_che_khuat_co_do_tin_cay_$(date +%Y%m%d_%H%M%S)"
printf '%s\n' 'Đã thấy đủ 10 topic. Bắt đầu ghi sau 10 giây.' \
  'Tính từ lúc bắt đầu ghi: 0–10 s hai góc nhìn rõ, 10–20 s chỉ che FRONT, 20–35 s mở lại.'
sleep 10
printf '%s\n' 'Bắt đầu ghi 35 giây.'
status=0
timeout --foreground --signal=INT 35s ros2 bag record -o "$bag" --topics "${topics[@]}" || status=$?
if [[ "$status" -ne 0 && "$status" -ne 124 ]]; then
  printf 'Ghi bag kết thúc với mã %s.\n' "$status" >&2
  exit "$status"
fi
ros2 bag info "$bag" | tee "${bag}_info.txt"
