"""Replay wrist fusion with a short-term consistency check on each Kinect."""

import argparse
import json
from collections import Counter
from pathlib import Path

from UR3_chan_doan_cap_lech_bag20 import DEFAULT_BAG
from UR3_lam_muot_khi_doi_nguon import step_mm
from UR3_so_sanh_do_tin_cay_bag20 import confidence_tracks
from UR3_so_sanh_lam_muot import GAP_LIMIT_NS, Sample, displacement_mm, load_pairs, select_source
from UR3_so_sanh_trung_binh_bag17 import describe, merged_track
from UR3_thu_loc_vung_bag20 import gate, read_landmarks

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


def report(filtered, scores):
    direct = [select_source(pair) for pair in filtered]
    mean = merged_track(filtered, max_merge_dist=float("inf"))
    _, weighted, _ = confidence_tracks(filtered, scores, direct, mean)
    checked, details = check_track(filtered, weighted)
    lines = [
        f"Sau lọc vùng FRONT/BACK {MIN_Y[0]:.2f}/{MIN_Y[1]:.2f}.",
        f"Ngưỡng thử: bước riêng mỗi camera {MAX_JUMP_MM:.0f} mm trong tối đa "
        f"{GAP_LIMIT_NS / 1e6:.0f} ms, lệch hai camera {MAX_DISAGREEMENT_MM:.0f} mm.",
    ]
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
    index = min(range(len(filtered)),
                key=lambda i: abs((filtered[i].stamp_ns - origin) / 1e9 - 11.002))
    for i in range(max(0, index - 1), min(len(filtered), index + 2)):
        states, gap, reason = details[i]
        readings = [f"{name} {state}" + (f" {jump:.1f} mm" if jump is not None else "")
                    for name, (state, jump) in zip(CAMERAS, states)]
        gap_label = f"{gap:.1f} mm" if gap is not None else "thiếu"
        elapsed = (filtered[i].stamp_ns - origin) / 1e9
        lines.append(f"{elapsed:.3f} s | {' / '.join(readings)} | lệch hai nguồn {gap_label} | {reason}")
    lines.append("Các ngưỡng được thử hồi cứu trên bag 20. Kết quả đo độ liên tục và độ phủ.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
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
        _, pairs = load_pairs(bag, pair, base)
        if not pairs:
            raise ValueError("Không có cặp khung xương trong 100 ms.")
        anchors, scores, counts = read_landmarks(bag, (pair["target_frame"], pair["source_frame"]))
        if not all(counts):
            raise ValueError("Thiếu landmarks JSON hợp lệ ở ít nhất một camera.")
        filtered, _ = gate(pairs, anchors, MIN_Y)
        result = report(filtered, scores)
        output = bag.parent / "24_thu_kiem_tra_nhay_3d_bag20.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra: {exc}\n")


if __name__ == "__main__":
    main()
