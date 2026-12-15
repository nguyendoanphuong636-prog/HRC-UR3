#!/usr/bin/env python3
"""Offline test of FRONT wrist correspondence with BACK as the reference."""

import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np


def match_wrists(pairs15, pairs16, distance_mm, threshold):
    stamps15 = [(p.stamp_ns, p.back_stamp_ns) for p in pairs15]
    stamps16 = [(p.stamp_ns, p.back_stamp_ns) for p in pairs16]
    if stamps15 != stamps16:
        raise ValueError("Hai lượt đọc ID 15 và ID 16 cho tập dấu thời gian ghép khác nhau.")

    corrected = list(pairs15)
    swapped = []
    counts = Counter()
    for i, (left, right) in enumerate(zip(pairs15, pairs16)):
        f15, f16, b15, b16 = left.front, right.front, left.back, right.back
        if any(point is None for point in (f15, f16, b15, b16)):
            counts["thiếu một hoặc nhiều điểm cổ tay"] += 1
            continue

        same = (distance_mm(f15, b15), distance_mm(f16, b16))
        crossed = (distance_mm(f16, b15), distance_mm(f15, b16))
        if max(crossed) <= threshold < min(same):
            corrected[i] = left._replace(front=f16)
            swapped.append(i)
            counts["ghép chéo phù hợp"] += 1
        elif max(same) <= threshold < min(crossed):
            counts["ghép cùng nhãn phù hợp"] += 1
        else:
            counts["chưa xác định từ khoảng cách"] += 1
    return corrected, swapped, counts


def distance_report(original, corrected, distance_mm, threshold):
    common = [(p, q) for p, q in zip(original, corrected)
              if all(point is not None for point in (p.front, p.back, q.front, q.back))]
    lines = [f"Khoảng cách ID 15 trong cùng {len(common)} cặp có hai nguồn sau lọc vùng."]
    if common:
        for label, samples in zip(("Theo nhãn gốc", "Sau thử ghép chéo FRONT"), zip(*common)):
            distances = [distance_mm(p.front, p.back) for p in samples]
            divergent = sum(d > threshold for d in distances)
            lines.append(f"  {label}: lệch > {threshold:g} mm {divergent}/{len(common)}. "
                         f"Trung vị {np.median(distances):.1f} mm. P90 {np.percentile(distances, 90):.1f} mm.")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    args = parser.parse_args()
    repo, bag = Path.cwd(), args.bag.expanduser()
    sys.path.insert(0, str(repo / "docs/experiments/20261214"))

    try:
        from UR3_so_sanh_lam_muot import displacement_mm, load_pairs
        from UR3_thu_kiem_tra_nhay_3d_bag20 import MAX_DISAGREEMENT_MM, MIN_Y, report
        from UR3_thu_loc_vung_bag20 import gate, read_landmarks

        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        pair = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        frames = pair["target_frame"], pair["source_frame"]
        print("Đang đọc và ghép cặp khớp 15, 16...", flush=True)
        _, left = load_pairs(bag, pair, base, wrist_id=15)
        _, right = load_pairs(bag, pair, base, wrist_id=16)
        if not left:
            raise ValueError("Không có cặp FRONT/BACK ghép được.")
        corrected, swapped, counts = match_wrists(left, right, displacement_mm, MAX_DISAGREEMENT_MM)
        anchors, scores, score_counts = read_landmarks(bag, frames, wrist_id=15)
        if not all(score_counts):
            raise ValueError("Thiếu bản tin landmark JSON ở ít nhất một camera.")
        if swapped:
            _, right_scores, _ = read_landmarks(bag, frames, wrist_id=16)
            for index in swapped:
                stamp = left[index].stamp_ns
                scores[0].pop(stamp, None)
                if stamp in right_scores[0]:
                    scores[0][stamp] = right_scores[0][stamp]

        before, _ = gate(left, anchors, MIN_Y, wrist_id=15)
        after, _ = gate(corrected, anchors, MIN_Y, wrist_id=15)
        lines = [
            f"Bag: {bag.name}",
            "Phép thử trên bag đã ghi, dùng nhãn BACK làm tham chiếu tại lượt đối chứng.",
            f"Số cặp FR/BA: {len(left)}. Kết quả đối chiếu trước lọc vùng:",
            *(f"  {reason}: {count} cặp" for reason, count in counts.most_common()),
            *distance_report(before, after, displacement_mm, MAX_DISAGREEMENT_MM),
            "",
            "Phát lại kiểm tra 3D sau khi áp dụng các cặp ghép chéo phù hợp:",
            report(after, scores, validation_pairs=corrected).strip(),
        ]
        result = "\n".join(lines) + "\n"
        output = bag.parent / f"30_thu_ghep_lai_FRONT_{bag.name}.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (ImportError, OSError, RuntimeError, TypeError, ValueError, KeyError) as exc:
        parser.exit(1, f"Dừng phân tích: {exc}\n")


if __name__ == "__main__":
    main()
