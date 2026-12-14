"""Evaluate the same 3D consistency rule on the separate bag-17 trial."""

import json
from pathlib import Path

from UR3_kiem_tra_mot_chu_ky_bag17 import DEFAULT_BAG
from UR3_lam_muot_khi_doi_nguon import WINDOW_NS
from UR3_so_sanh_lam_muot import load_pairs
from UR3_so_sanh_trung_binh_bag17 import merged_track
from UR3_thu_kiem_tra_nhay_3d_bag20 import check_track, metrics, step_summary

CASE_TIMES = (14.716, 14.852, 15.014, 15.171, 20.978, 21.115, 21.282)
RETURN_TIME = 21.115


def summarize(pairs):
    baseline = merged_track(pairs, max_merge_dist=float("inf"))
    checked, details = check_track(pairs, baseline)
    baseline_steps, checked_steps = metrics(baseline), metrics(checked)
    common = sorted(baseline_steps.keys() & checked_steps.keys())
    lines = ["Bag 17 | dùng trung bình cộng vì bag này chưa ghi điểm tin cậy 2D."]
    for label, track, steps in (
        ("Trung bình cộng", baseline, baseline_steps),
        ("Trung bình cộng + kiểm tra 3D", checked, checked_steps),
    ):
        coverage = sum(sample.position is not None for sample in track)
        lines.append(f"{label}: có tọa độ {coverage}/{len(track)} | {step_summary(steps.values())}")
    lines.append(f"Đối chiếu trên cùng {len(common)} bước:")
    lines.append(f"  Trung bình cộng: {step_summary(baseline_steps[i] for i in common)}")
    lines.append(f"  Trung bình cộng + kiểm tra 3D: {step_summary(checked_steps[i] for i in common)}")
    origin = pairs[0].stamp_ns
    for target in CASE_TIMES:
        i = min(range(len(pairs)), key=lambda j: abs((pairs[j].stamp_ns - origin) / 1e9 - target))
        elapsed = (pairs[i].stamp_ns - origin) / 1e9
        if abs(elapsed - target) > 0.050:
            continue
        states, gap, reason = details[i]
        gap_label = f"{gap:.1f} mm" if gap is not None else "thiếu"
        lines.append(f"{elapsed:.3f} s | FRONT {states[0][0]} / BACK {states[1][0]} "
                     f"| lệch hai nguồn {gap_label} | {reason}")
        if target == RETURN_TIME:
            anchor = pairs[i].stamp_ns
            for label, steps in (("Trung bình cộng", baseline_steps), ("Có kiểm tra 3D", checked_steps)):
                window = [distance for j, distance in steps.items()
                          if j >= i and pairs[j].stamp_ns <= anchor + WINDOW_NS]
                peak = f"{max(window):.1f} mm" if window else "thiếu mẫu"
                lines.append(f"  {label} | đỉnh 600 ms từ mốc FRONT quay lại: {peak} (n={len(window)})")
    lines.append("Áp dụng cùng phép kiểm tra 3D đã thử trên bag 20, giữ nguyên các ngưỡng.")
    return "\n".join(lines) + "\n"


def main():
    bag = DEFAULT_BAG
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
        result = summarize(pairs)
        output = bag.parent / "25_kiem_chung_nhay_3d_bag17.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        raise SystemExit(f"Không hoàn tất kiểm tra: {exc}") from exc


if __name__ == "__main__":
    main()
