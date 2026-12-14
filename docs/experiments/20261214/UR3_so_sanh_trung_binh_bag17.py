"""Compare selection and averaging off-line using wrist ID 16 from bag 17."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_kiem_tra_mot_chu_ky_bag17 import DEFAULT_BAG, find_occlusion
from UR3_lam_muot_khi_doi_nguon import WINDOW_NS, step_mm
from UR3_so_sanh_lam_muot import Sample, WRIST_ID, load_pairs, select_source
from ur3_human_fusion.fusion_core import fuse


def merged_track(pairs, **options):
    track = []
    for pair in pairs:
        front = {} if pair.front is None else {WRIST_ID: pair.front}
        back = {} if pair.back is None else {WRIST_ID: pair.back}
        fused, _ = fuse(front, back, (WRIST_ID,), **options)
        point = np.asarray(fused[WRIST_ID]) if WRIST_ID in fused else None
        track.append(Sample(pair.stamp_ns, "", point))
    return track


def describe(values):
    if not len(values):
        return "không có mẫu"
    return (f"n={len(values)}, trung vị {np.median(values):.1f} mm, "
            f"P90 {np.percentile(values, 90):.1f} mm")


def compare(pairs):
    origin = pairs[0].stamp_ns
    times = [(p.stamp_ns - origin) / 1e9 for p in pairs]
    raw = [select_source(p) for p in pairs]
    run = find_occlusion(raw, times)
    event = next((i for i in range(run[1], len(raw)) if raw[i].source == "FRONT"), None) if run else None
    if event is not None and (raw[event - 1].source != "BACK" or step_mm(raw, event) is None):
        event = None

    both = np.array([1000 * np.linalg.norm(p.front - p.back) for p in pairs
                     if p.front is not None and p.back is not None])
    lines = [f"ID {WRIST_ID} | {len(pairs)} cặp ghép",
             f"Khoảng cách giữa hai camera khi cùng có tọa độ: {describe(both)}",
             f"Cặp vượt ngưỡng gộp mặc định 200 mm: {int(np.count_nonzero(both > 200))}/{len(both)}"]
    if event is None:
        lines.append("Không tìm thấy lần quay về FRONT liền kề để tính cửa sổ 600 ms.")
    else:
        lines.append(f"Mốc quay về FRONT theo DIRECT: {times[event]:.3f} s.")
    tracks = (
        ("DIRECT", raw),
        ("Trung bình cộng", merged_track(pairs, max_merge_dist=float("inf"))),
        ("Trung bình có ngưỡng 200 mm", merged_track(pairs)),
    )
    for label, track in tracks:
        count = sum(sample.position is not None for sample in track)
        all_steps = [(i, value) for i in range(1, len(track))
                     if (value := step_mm(track, i)) is not None]
        lines.append(f"{label}: có tọa độ {count}/{len(track)}. "
                     f"Bước dịch chuyển cả lượt: {describe([value for _, value in all_steps])}.")
        if event is None:
            continue
        anchor = track[event].stamp_ns
        window_steps = [value for i, value in all_steps
                        if i >= event and track[i].stamp_ns <= anchor + WINDOW_NS]
        first = step_mm(track, event)
        lines.append(f"  Bước tại mốc quay về {first:.1f} mm, đỉnh chung 600 ms "
                     f"{max(window_steps):.1f} mm (n={len(window_steps)}).")
    lines.append("So độ liên tục của đầu ra. Chưa có tọa độ tham chiếu của cổ tay theo thời gian.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    args = parser.parse_args()
    bag = args.bag.expanduser()
    try:
        pair = json.loads(Path("tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads(Path(
            "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json"
        ).read_text())
        print(f"Đang đọc {bag.name} ...", flush=True)
        _, pairs = load_pairs(bag, pair, base)
        if not pairs:
            raise ValueError("Không có cặp ghép trong 100 ms.")
        result = compare(pairs)
        output = bag.parent / "18_so_sanh_trung_binh_bag17.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất phép so sánh: {exc}\n")


if __name__ == "__main__":
    main()
