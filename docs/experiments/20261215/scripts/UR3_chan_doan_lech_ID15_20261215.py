#!/usr/bin/env python3
"""Compare calibrated wrist and torso geometry in a post-correction Kinect bag."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np


JOINTS = (0, 11, 12, 15, 16, 23, 24)
DEFAULT_TIMES = (7.0, 12.0, 17.041, 37.492, 39.0, 46.0)


def elapsed(pair, origin):
    return (pair.stamp_ns - origin) / 1e9


def vector_mm(delta):
    dx, dy, dz = 1000 * delta
    return f"({dx:+.1f}, {dy:+.1f}, {dz:+.1f}) mm"


def phase_lines(pairs, origin):
    lines = ["ID 15 theo các khoảng thời gian. Vectơ sai lệch là FRONT trừ BACK."]
    for label, start, end in (
        ("Trước khi che", 3.0, 15.0),
        ("Trong khi che", 19.0, 37.0),
        ("Sau khi quay lại", 38.0, 52.0),
    ):
        rows = [pair for pair in pairs if start <= elapsed(pair, origin) < end]
        deltas = [pair.front - pair.back for pair in rows
                  if pair.front is not None and pair.back is not None]
        heading = f"{label} {start:g}–{end:g} s: {len(deltas)}/{len(rows)} cặp có hai nguồn"
        if deltas:
            distances = np.linalg.norm(deltas, axis=1) * 1000
            lines.append(f"{heading} | lệch trung vị {np.median(distances):.1f} mm, "
                         f"P90 {np.percentile(distances, 90):.1f} mm | "
                         f"vectơ trung vị {vector_mm(np.median(deltas, axis=0))}")
        else:
            lines.append(heading)
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    args = parser.parse_args()
    repo = Path.cwd()
    bag = args.bag.expanduser()
    sys.path.insert(0, str(repo / "docs/experiments/20261214"))

    try:
        from UR3_chan_doan_lech_hai_camera import (
            capture, depth_description, distance_text, in_base_link, read_xyz,
        )
        from UR3_kiem_tra_front_bat_lai import save_overlays
        from UR3_so_sanh_lam_muot import load_pairs
        from ur3_pose_tracking_3d.core import JOINT_IDS

        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        pair_cfg = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base_cfg = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        print("Đang ghép cặp ID 15. Quy ước thời gian tính từ cặp ghép đầu tiên.", flush=True)
        _, pairs = load_pairs(bag, pair_cfg, base_cfg, wrist_id=15)
        if not pairs:
            raise ValueError("Không có cặp FRONT/BACK ghép được.")
        origin = pairs[0].stamp_ns
        ranks = {
            min(range(len(pairs)), key=lambda i: abs(elapsed(pairs[i], origin) - seconds))
            for seconds in DEFAULT_TIMES
        }
        selected = [pairs[i] for i in sorted(ranks)]
        targets = {
            "front": {p.stamp_ns for p in selected},
            "back": {p.back_stamp_ns for p in selected},
        }
        indices = {joint: JOINT_IDS.index(joint) for joint in JOINTS}

        print("Đang đọc ảnh depth và khớp tại các mốc đối chứng...", flush=True)
        data, info = capture(bag, targets)
        lines = [f"Bag: {bag.name}", *phase_lines(pairs, origin)]
        for pair in selected:
            skew = abs(pair.stamp_ns - pair.back_stamp_ns) / 1e6
            lines.append(f"\nMốc {elapsed(pair, origin):.3f} s | lệch stamp {skew:.1f} ms")
            common = {}
            for side, stamp in (("front", pair.stamp_ns), ("back", pair.back_stamp_ns)):
                frame = data[side].get(stamp, {})
                raw = read_xyz(frame.get("pose"), indices)
                common[side] = {
                    jid: in_base_link(xyz, side, pair_cfg, base_cfg) for jid, xyz in raw.items()
                }
                xyz = raw.get(15)
                if xyz is None:
                    lines.append(f"  {side.upper()} ID 15 thiếu tọa độ 3D")
                    continue
                intrinsics = frame.get("info", info[side].get("first"))
                depth = depth_description(xyz, frame.get("depth"), intrinsics, "info" in frame)
                lines.append(f"  {side.upper()} ID 15: Z quang học {xyz[2]:.3f} m | {depth}")

            front, back = common["front"], common["back"]
            matching = ", ".join(f"{j}: {distance_text(front.get(j), back.get(j))}" for j in JOINTS)
            lines.append(f"  Lệch cùng ID trong base_link: {matching}")
            cross = ", ".join(
                f"F{i}–B{j}: {distance_text(front.get(i), back.get(j))}"
                for i, j in ((15, 16), (16, 15))
            )
            lines.append(f"  Ghép chéo cổ tay: {cross}")
            if 15 in front and 15 in back:
                lines.append(f"  ID 15 FRONT trừ BACK: {vector_mm(front[15] - back[15])}")

        result = "\n".join(lines) + "\n"
        report = bag.parent / f"29_chan_doan_hinh_hoc_{bag.name}_id15.txt"
        report.write_text(result, encoding="utf-8")
        print(result, end="", flush=True)
        print(f"Đã lưu bảng: {report}", flush=True)
        overlay = bag.parent / f"29_overlay_{bag.name}_id15.png"
        save_overlays(bag, overlay, selected, origin)
        print(f"Đã lưu ảnh: {overlay}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Dừng chẩn đoán: {exc}\n")


if __name__ == "__main__":
    main()
