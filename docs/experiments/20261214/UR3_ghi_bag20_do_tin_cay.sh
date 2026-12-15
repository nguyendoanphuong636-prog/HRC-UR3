#!/usr/bin/env bash
# Record one occlusion cycle with 2D landmark probabilities for each camera.
set -u
set -o pipefail

report_dir="${UR3_REPORT_DIR:-$HOME/ur3_experiment_data/bao_cao_20261214}"
solo="${UR3_SOLO:-0}"
voice="${UR3_SOLO_VOICE:-0}"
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
duration=35
cue_pid=""
voice_file=""

signal_phase() {
  local bells="$1" message="$2" speech="${3:-$2}" i
  local sound=/usr/share/sounds/freedesktop/stereo/bell.oga
  printf '%s\n' "$message"
  if [[ "$voice" == 1 ]]; then
    "$synth" -v vi -s 140 -w "$voice_file" "$speech" &&
      timeout 15s "$player" "$voice_file"
    return
  fi
  for ((i=0; i<bells; i++)); do
    if ! { [[ -r "$sound" ]] && command -v paplay >/dev/null && paplay "$sound" 2>/dev/null; }; then
      printf '\a'
    fi
    if ((i + 1 < bells)); then
      sleep 0.35
    fi
  done
}

cleanup_cues() {
  if [[ -n "$cue_pid" ]]; then
    kill "$cue_pid" 2>/dev/null || true
    wait "$cue_pid" 2>/dev/null || true
  fi
}

cleanup() {
  cleanup_cues
  if [[ -n "$voice_file" ]]; then
    rm -f -- "$voice_file"
  fi
}

if [[ "$solo" == 1 ]]; then
  duration=55
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  if [[ "$voice" == 1 ]]; then
    if ! synth=$(command -v espeak-ng || command -v espeak); then
      printf '%s\n' 'Cần espeak-ng để phát lời nhắc tiếng Việt.' >&2
      exit 1
    fi
    if ! player=$(command -v paplay || command -v pw-play || command -v aplay); then
      printf '%s\n' 'Cần paplay, pw-play hoặc aplay để phát lời nhắc.' >&2
      exit 1
    fi
    voice_file=$(mktemp --suffix=.wav) || exit 1
    if ! signal_phase 0 'Thử lời nhắc tiếng Việt.' 'Đây là lời nhắc thử. Hãy nghe rõ trước khi bắt đầu.'; then
      printf '%s\n' 'Phát lời nhắc thử thất bại. Kiểm tra đầu ra âm thanh.' >&2
      exit 1
    fi
    read -r -p 'Nếu nghe rõ và đã sẵn sàng, nhấn Enter để đếm ngược 10 giây. ' || exit 1
  else
    signal_phase 2 'Thử chuông. Sau 10 giây sẽ ghi. Đứng sao cho cả hai góc thấy cổ tay trái.'
    printf '%s\n' 'Trong lượt ghi, một tiếng báo xoay người che cổ tay khỏi FRONT. Hai tiếng báo quay lại.'
  fi
else
  printf '%s\n' 'Đã thấy đủ 10 topic. Bắt đầu ghi sau 10 giây.' \
    'Tính từ lúc bắt đầu ghi: 0–10 s hai góc nhìn rõ, 10–20 s chỉ che FRONT, 20–35 s mở lại.'
fi
sleep 10
printf 'Bắt đầu ghi %s giây.\n' "$duration"
if [[ "$solo" == 1 ]]; then
  (
    SECONDS=0
    if [[ "$voice" == 1 ]]; then
      signal_phase 0 'Bắt đầu. Để hai góc nhìn thấy cổ tay trái.' \
        'Bắt đầu ghi. Đứng yên, để cả hai camera thấy cổ tay trái.'
    fi
    if ((SECONDS < 15)); then sleep "$((15 - SECONDS))"; fi
    signal_phase 1 'Che FRONT. Dùng thân người che cổ tay trái, để BACK vẫn thấy.' \
      'Bây giờ xoay chậm. Dùng thân người che cổ tay trái khỏi camera trước. Giữ tư thế.'
    if ((SECONDS < 35)); then sleep "$((35 - SECONDS))"; fi
    signal_phase 2 'Mở FRONT. Quay lại để hai góc cùng thấy cổ tay trái.' \
      'Bây giờ quay lại. Để hai camera thấy cổ tay trái. Giữ tư thế đến hết.'
  ) &
  cue_pid=$!
fi
status=0
timeout --foreground --signal=INT "${duration}s" ros2 bag record -o "$bag" --topics "${topics[@]}" || status=$?
cleanup_cues
cue_pid=""
if [[ "$status" -ne 0 && "$status" -ne 124 ]]; then
  printf 'Ghi bag kết thúc với mã %s.\n' "$status" >&2
  exit "$status"
fi
printf 'Bag: %s\n' "$bag"
ros2 bag info "$bag" | tee "${bag}_info.txt"
