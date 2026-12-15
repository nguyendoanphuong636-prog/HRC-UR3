"""Replay wrist fusion with a short-term consistency check on each Kinect."""

import argparse
import json
from collections import Counter
from pathlib import Path

from UR3_chan_doan_cap_lech_bag20 import DEFAULT_BAG
from UR3_kiem_tra_ba_chu_ky import back_runs
from UR3_lam_muot_khi_doi_nguon import WINDOW_NS, step_mm
from UR3_so_sanh_do_tin_cay_bag20 import confidence_tracks, reacquisition
from UR3_so_sanh_lam_muot import (
    GAP_LIMIT_NS, WRIST_ID, Sample, displacement_mm, load_pairs, select_source,
)
from UR3_so_sanh_trung_binh_bag17 import describe, merged_track
from UR3_thu_loc_vung_bag20 import gate, overview, read_landmarks

MAX_JUMP_MM = 400.0
MAX_DISAGREEMENT_MM = 200.0
MIN_Y = (0.46, 0.36)
CAMERAS = ("FRONT", "BACK")


def evaluate_observation(previous, stamp, point):
    if point is None:
        return "thiếu", None
    if previous is None or not 0 < stamp - previous[0] <= GAP_LIMIT_NS:
        return "chưa có mốc gần", None
    jump = displacement_mm(previous[1], point)
    return ("nhảy" if jump > MAX_JUMP_MM else "liên tục"), jump


def check_track(pairs, weighted):
    last = [None, None]
    track, diagnostics = [], []
    for pair, mean in zip(pairs, weighted):
        points = pair.front, pair.back
        stamps = pair.stamp_ns, pair.back_stamp_ns
        states = [evaluate_observation(anchor, stamp, point)
                  for anchor, stamp, point in zip(last, stamps, points)]
        candidates = []
        for camera, ((state, _), stamp, point) in enumerate(zip(states, stamps, points)):
            if point is not None and state != "nhảy":
                last[camera] = (stamp, point)
                candidates.append(camera)

        overlap = pair.front is not None and pair.back is not None
        distance = displacement_mm(*points) if overlap else None
        conflicting = distance is not None and distance > MAX_DISAGREEMENT_MM
        selected = Sample(pair.stamp_ns, "MISSING", None)
        if conflicting:
            stable = [i for i in candidates if states[i][0] == "liên tục"]
            if len(candidates) == len(stable) == 1:
                i = stable[0]
                selected = Sample(pair.stamp_ns, CAMERAS[i], points[i])
                reason = f"dùng {CAMERAS[i]} vì nguồn kia nhảy"
            else:
                reason = "hai nguồn bất đồng"
        elif len(candidates) == 2:
            selected, reason = mean, "hai nguồn phù hợp"
        elif candidates:
            i = candidates[0]
            selected = Sample(pair.stamp_ns, CAMERAS[i], points[i])
            reason = f"dùng {CAMERAS[i]}"
        else:
            reason = "loại bước nhảy" if any(state == "nhảy" for state, _ in states) else "thiếu cả hai"
        track.append(selected)
        diagnostics.append((states, distance, reason))
    return track, diagnostics


def metrics(track):
    return {i: step for i in range(1, len(track))
            if (step := step_mm(track, i)) is not None}


def step_summary(steps):
    values = list(steps)
    maximum = f", max {max(values):.1f} mm" if values else ""
    return describe(values) + maximum


def report(filtered, scores, *, validation_pairs=None):
    direct = [select_source(pair) for pair in filtered]
    mean = merged_track(filtered, max_merge_dist=float("inf"))
    _, weighted, overlap = confidence_tracks(filtered, scores, direct, mean)
    checked, details = check_track(filtered, weighted)
    lines = [
        f"Sau lọc vùng FRONT/BACK {MIN_Y[0]:.2f}/{MIN_Y[1]:.2f}.",
        f"Ngưỡng thử: bước riêng mỗi camera {MAX_JUMP_MM:.0f} mm trong tối đa "
        f"{GAP_LIMIT_NS / 1e6:.0f} ms, lệch hai camera {MAX_DISAGREEMENT_MM:.0f} mm.",
    ]
    if validation_pairs is not None:
        usable = sum(row[4] for row in overlap)
        lines.extend((
            overview("Trước lọc vùng", validation_pairs),
            overview("Sau lọc vùng", filtered),
            f"Dùng được hai điểm tin cậy cùng stamp ở {usable}/{len(overlap)} cặp hai nguồn sau lọc.",
        ))
        if usable == 0:
            lines.append("Lượt ghi này chưa có bằng chứng để đánh giá hợp nhất có trọng số 2D.")
    for label, track in (("DIRECT", direct), ("Trọng số 2D", weighted), ("Trọng số + kiểm tra 3D", checked)):
        output_count = sum(sample.position is not None for sample in track)
        lines.append(f"{label}: có tọa độ {output_count}/{len(track)} | {step_summary(metrics(track).values())}")
    weighted_steps, checked_steps = metrics(weighted), metrics(checked)
    common = sorted(weighted_steps.keys() & checked_steps.keys())
    lines.append(f"Đối chiếu trên cùng {len(common)} bước:")
    lines.append(f"  Trọng số 2D: {step_summary(weighted_steps[i] for i in common)}")
    lines.append(f"  Trọng số + kiểm tra 3D: {step_summary(checked_steps[i] for i in common)}")
    for reason, count in Counter(reason for _, _, reason in details).most_common():
        lines.append(f"  {reason}: {count} cặp")

    origin = filtered[0].stamp_ns
    if validation_pairs is None:
        index = min(range(len(filtered)),
                    key=lambda i: abs((filtered[i].stamp_ns - origin) / 1e9 - 11.002))
    else:
        raw = [select_source(pair) for pair in validation_pairs]
        front_missing = sum(pair.front is None for pair in validation_pairs)
        if front_missing:
            back_only = sum(sample.source == "BACK" for sample in raw)
            lines.append(
                f"Trước lọc: FRONT thiếu {front_missing}/{len(raw)} cặp. "
                f"BACK bù được {back_only}/{front_missing} cặp FRONT thiếu."
            )
        else:
            lines.append("Trước lọc: FRONT có tọa độ ở tất cả các cặp ghép.")
        runs = back_runs(raw)
        if runs:
            start, end = max(runs, key=lambda run: raw[run[1] - 1].stamp_ns - raw[run[0]].stamp_ns)
            start_s = (raw[start].stamp_ns - origin) / 1e9
            end_s = (raw[end - 1].stamp_ns - origin) / 1e9
            lines.append(
                f"Đoạn chỉ BACK dài nhất: {start_s:.3f}–{end_s:.3f} s "
                f"({end_s - start_s:.3f} s, {end - start} cặp)."
            )
        event = reacquisition(raw)
        if event is None:
            lines.append("Chưa tìm thấy bước BACK → FRONT liền kề sau đoạn chỉ BACK dài nhất.")
        else:
            stamp = raw[event].stamp_ns
            local = [i for i in common if event <= i and filtered[i].stamp_ns <= stamp + WINDOW_NS]
            lines.append(
                f"Ứng viên FRONT bắt lại: {(stamp - origin) / 1e9:.3f} s. "
                "Đối chiếu overlay để xác nhận chu kỳ che."
            )
            lines.append(f"Cửa sổ 600 ms tính từ mốc này có {len(local)} bước chung.")
            if local:
                before = max(weighted_steps[i] for i in local)
                after = max(checked_steps[i] for i in local)
                lines.append(f"Đỉnh trên các bước chung trong cửa sổ: {before:.1f} → {after:.1f} mm.")
        index = max(weighted_steps, key=weighted_steps.get, default=0)
        lines.append("Các mẫu quanh bước lớn nhất của phương án trọng số 2D (mẫu đầu nếu không có bước):")
    for i in range(max(0, index - 1), min(len(filtered), index + 2)):
        states, gap, reason = details[i]
        readings = [f"{name} {state}" + (f" {jump:.1f} mm" if jump is not None else "")
                    for name, (state, jump) in zip(CAMERAS, states)]
        gap_label = f"{gap:.1f} mm" if gap is not None else "thiếu"
        elapsed = (filtered[i].stamp_ns - origin) / 1e9
        lines.append(f"{elapsed:.3f} s | {' / '.join(readings)} | lệch hai nguồn {gap_label} | {reason}")
    if validation_pairs is None:
        lines.append("Các ngưỡng được thử hồi cứu trên bag 20. Kết quả đo độ liên tục và độ phủ.")
    else:
        lines.append("Lượt kiểm chứng dùng nguyên ngưỡng từ bag 20. Các chỉ số đo độ liên tục và độ phủ.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--wrist-id", type=int, choices=(15, 16), default=WRIST_ID,
                        help="ID MediaPipe theo nhãn trong bag (mặc định 16 cho bag cũ).")
    args = parser.parse_args()
    bag = args.bag.expanduser()
    try:
        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        pair = json.loads(Path("tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads(Path(
            "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json"
        ).read_text())
        print(f"Đang đọc {bag.name} ...", flush=True)
        _, pairs = load_pairs(bag, pair, base, wrist_id=args.wrist_id)
        if not pairs:
            raise ValueError("Không có cặp khung xương trong 100 ms.")
        frames = pair["target_frame"], pair["source_frame"]
        anchors, scores, counts = read_landmarks(bag, frames, wrist_id=args.wrist_id)
        if not all(counts):
            raise ValueError("Thiếu landmarks JSON hợp lệ ở ít nhất một camera.")
        filtered, _ = gate(pairs, anchors, MIN_Y, wrist_id=args.wrist_id)
        original = bag.name == DEFAULT_BAG.name and args.wrist_id == WRIST_ID
        result = report(filtered, scores, validation_pairs=None if original else pairs)
        suffix = "" if args.wrist_id == WRIST_ID else f"_id{args.wrist_id}"
        name = ("24_thu_kiem_tra_nhay_3d_bag20.txt" if original
                else f"26_kiem_chung_nhay_3d_{bag.name}{suffix}.txt")
        output = bag.parent / name
        result = f"Bag: {bag.name}\nKhớp kiểm chứng: ID {args.wrist_id}\n{result}" if not original else result
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra: {exc}\n")


if __name__ == "__main__":
    main()
