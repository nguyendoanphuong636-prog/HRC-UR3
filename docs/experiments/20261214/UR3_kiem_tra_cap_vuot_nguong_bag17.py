"""Inspect both Kinect views around wrist pairs outside the 200 mm fusion threshold."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_chan_doan_lech_hai_camera import capture, depth_description, read_xyz
from UR3_kiem_tra_front_bat_lai import save_overlays
from UR3_kiem_tra_mot_chu_ky_bag17 import DEFAULT_BAG
from UR3_lam_muot_khi_doi_nguon import step_mm
from UR3_so_sanh_lam_muot import Sample, WRIST_ID, load_pairs
from UR3_so_sanh_trung_binh_bag17 import merged_track

MERGE_LIMIT_MM = 200.0


def distant_pairs(pairs):
    selected = []
    for i, pair in enumerate(pairs):
        if pair.front is None or pair.back is None:
            continue
        distance = 1000 * np.linalg.norm(pair.front - pair.back)
        if distance > MERGE_LIMIT_MM:
            selected.append((i, distance))
    return selected


def context_indices(length, outliers):
    return sorted({j for i, _ in outliers for j in range(max(0, i - 1), min(length, i + 2))})


def surrounding_steps(track, index):
    values = (step_mm(track, i) if 0 < i < len(track) else None for i in (index, index + 1))
    return " / ".join(f"{value:.1f} mm" if value is not None else "—" for value in values)


def inspect(bag, pairs, joint_ids, save_image):
    outliers = distant_pairs(pairs)
    lines = [f"Bag: {bag.name} | ID {WRIST_ID} | cặp ghép: {len(pairs)}",
             f"Cặp lệch trên {MERGE_LIMIT_MM:.0f} mm: {len(outliers)}"]
    if not outliers:
        return lines

    origin = pairs[0].stamp_ns
    indices = context_indices(len(pairs), outliers)
    nearby = [pairs[i] for i in indices]
    targets = {
        "front": {pair.stamp_ns for pair in nearby},
        "back": {pair.back_stamp_ns for pair in nearby},
    }
    print("Đang đọc depth cùng stamp quanh các cặp vượt ngưỡng ...", flush=True)
    data, info = capture(bag, targets)
    wrist_index = {WRIST_ID: list(joint_ids).index(WRIST_ID)}
    tracks = (
        ("FRONT", [Sample(p.stamp_ns, "FRONT", p.front) for p in pairs]),
        ("BACK", [Sample(p.back_stamp_ns, "BACK", p.back) for p in pairs]),
        ("Trung bình cộng", merged_track(pairs, max_merge_dist=float("inf"))),
        ("Trung bình có ngưỡng", merged_track(pairs)),
    )
    flagged = dict(outliers)
    for i in indices:
        pair = pairs[i]
        stamp_offset = abs(pair.stamp_ns - pair.back_stamp_ns) / 1e6
        label = "Vượt ngưỡng" if i in flagged else "Mẫu kề"
        lines.append(f"{label} | {(pair.stamp_ns - origin) / 1e9:.3f} s | "
                     f"lệch stamp {stamp_offset:.1f} ms")
        if pair.front is not None and pair.back is not None:
            lines.append(f"  Khoảng cách FRONT–BACK: {1000 * np.linalg.norm(pair.front - pair.back):.1f} mm")
        for camera, stamp in (("front", pair.stamp_ns), ("back", pair.back_stamp_ns)):
            records = data[camera].get(stamp, {})
            xyz = read_xyz(records.get("pose"), wrist_index).get(WRIST_ID)
            if xyz is None:
                lines.append(f"  {camera.upper()}: thiếu tọa độ")
                continue
            detail = depth_description(xyz, records.get("depth"),
                                       records.get("info", info[camera].get("first")), "info" in records)
            lines.append(f"  {camera.upper()}: Z gốc {xyz[2]:.3f} m | {detail}")
        if i in flagged:
            for title, track in tracks:
                lines.append(f"  Bước từ mẫu trước / sang mẫu sau, {title}: {surrounding_steps(track, i)}")
    if save_image:
        output = bag.parent / "19_overlay_cap_vuot_nguong_bag17.png"
        save_overlays(bag, output, nearby, origin)
        print(f"Đã lưu ảnh: {output}", flush=True)
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--no-overlay", action="store_true")
    args = parser.parse_args()
    bag = args.bag.expanduser()
    try:
        from ur3_pose_tracking_3d.node import JOINT_IDS

        pair = json.loads(Path("tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads(Path(
            "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json"
        ).read_text())
        print(f"Đang đọc {bag.name} ...", flush=True)
        _, pairs = load_pairs(bag, pair, base)
        if not pairs:
            raise ValueError("Không có cặp ghép trong 100 ms.")
        result = "\n".join(inspect(bag, pairs, JOINT_IDS, not args.no_overlay)) + "\n"
        output = bag.parent / "19_cap_vuot_nguong_bag17.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra: {exc}\n")


if __name__ == "__main__":
    main()
