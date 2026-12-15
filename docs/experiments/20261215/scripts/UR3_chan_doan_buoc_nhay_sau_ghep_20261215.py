#!/usr/bin/env python3
"""Trace the largest 3D output step left after offline wrist correspondence."""

import argparse
import json
from pathlib import Path
import sys

from UR3_thu_ghep_lai_co_tay_FRONT_20261215 import match_wrists


def format_point(point):
    return "thiếu" if point is None else "(" + ", ".join(f"{x:+.3f}" for x in point) + ") m"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    args = parser.parse_args()
    repo, bag = Path.cwd(), args.bag.expanduser()
    sys.path.insert(0, str(repo / "docs/experiments/20261214"))

    try:
        from UR3_kiem_tra_front_bat_lai import save_overlays
        from UR3_so_sanh_do_tin_cay_bag20 import confidence_tracks
        from UR3_so_sanh_lam_muot import displacement_mm, load_pairs, select_source
        from UR3_so_sanh_trung_binh_bag17 import merged_track
        from UR3_thu_kiem_tra_nhay_3d_bag20 import MAX_DISAGREEMENT_MM, MIN_Y, check_track, metrics
        from UR3_thu_loc_vung_bag20 import gate, read_landmarks

        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        pair_cfg = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base_cfg = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        frames = pair_cfg["target_frame"], pair_cfg["source_frame"]
        print("Đang đọc bag và tái tạo phép ghép cổ tay...", flush=True)
        _, left = load_pairs(bag, pair_cfg, base_cfg, wrist_id=15)
        _, right = load_pairs(bag, pair_cfg, base_cfg, wrist_id=16)
        corrected, swaps, _ = match_wrists(left, right, displacement_mm, MAX_DISAGREEMENT_MM)
        anchors, scores, counts = read_landmarks(bag, frames, wrist_id=15)
        if not all(counts):
            raise ValueError("Thiếu landmarks JSON ở ít nhất một camera.")
        if swaps:
            _, scores16, _ = read_landmarks(bag, frames, wrist_id=16)
            for i in swaps:
                stamp = corrected[i].stamp_ns
                scores[0].pop(stamp, None)
                if stamp in scores16[0]:
                    scores[0][stamp] = scores16[0][stamp]
        filtered, _ = gate(corrected, anchors, MIN_Y, wrist_id=15)
        direct = [select_source(p) for p in filtered]
        averages = merged_track(filtered, max_merge_dist=float("inf"))
        _, weighted, _ = confidence_tracks(filtered, scores, direct, averages)
        checked, details = check_track(filtered, weighted)
        checked_steps = metrics(checked)
        if not checked_steps:
            raise ValueError("Không có bước đầu ra 3D đủ điều kiện để chẩn đoán.")
        index = max(checked_steps, key=checked_steps.get)
        origin = filtered[0].stamp_ns
        local = list(range(max(0, index - 2), min(len(filtered), index + 3)))
        swap_indices = set(swaps)
        interval = (checked[index].stamp_ns - checked[index - 1].stamp_ns) / 1e6
        lines = [
            f"Bag: {bag.name}",
            f"Bước lớn nhất sau kiểm tra 3D: {checked_steps[index]:.1f} mm trong {interval:.1f} ms.",
            f"Nguồn hai mẫu đầu ra: {checked[index - 1].source} → {checked[index].source}.",
        ]
        for i in local:
            pair = filtered[i]
            elapsed = (pair.stamp_ns - origin) / 1e9
            states, gap, reason = details[i]
            p = checked[i]
            applied_id = 16 if i in swap_indices else 15
            lines.append(f"\nMốc {elapsed:.3f} s | ID xét ở FRONT: {applied_id}, BACK: 15")
            lines.append(f"  FRONT ID 15 nguyên gốc: {format_point(left[i].front)}")
            lines.append(f"  FRONT ID 16 nguyên gốc: {format_point(right[i].front)}")
            lines.append(f"  Sau lọc vùng: FRONT {format_point(pair.front)} | BACK {format_point(pair.back)}")
            for side, (state, jump) in zip(("FRONT", "BACK"), states):
                detail = f" | bước riêng {jump:.1f} mm" if jump is not None else ""
                lines.append(f"  {side}: {state}{detail}")
            if gap is not None:
                lines.append(f"  Lệch hai nguồn trong cùng cặp: {gap:.1f} mm")
            lines.append(f"  Trọng số 2D: {weighted[i].source} {format_point(weighted[i].position)}")
            lines.append(f"  Đầu ra 3D: {p.source} {format_point(p.position)} | {reason}")

        result = "\n".join(lines) + "\n"
        report = bag.parent / f"31_buoc_nhay_sau_ghep_{bag.name}.txt"
        report.write_text(result, encoding="utf-8")
        print(result, end="", flush=True)
        overlay = bag.parent / f"31_overlay_buoc_nhay_sau_ghep_{bag.name}.png"
        save_overlays(bag, overlay, [corrected[i] for i in local], origin)
        print(f"Đã lưu bảng: {report}")
        print(f"Đã lưu ảnh: {overlay}")
    except (OSError, ImportError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"Dừng chẩn đoán: {exc}\n")


if __name__ == "__main__":
    main()
