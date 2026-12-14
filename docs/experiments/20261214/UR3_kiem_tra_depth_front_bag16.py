"""Locate FRONT wrist-depth disagreements and inspect exact-stamp depth data."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_chan_doan_lech_hai_camera import capture, depth_description, read_xyz
from UR3_kiem_tra_front_bat_lai import load_pairs, save_overlays

DEFAULT_BAG = (Path.home() / "ur3_experiment_data/bao_cao_20261214"
               / "16_kiem_tra_depth_front_20261214_200039")
WRIST_ID = 16
MIN_SEPARATION_NS = 400_000_000


def residuals(pairs, base):
    # Back points from load_pairs are already transformed into base_link.
    rotation = np.asarray(base["R"])
    candidates = []
    for pair in pairs:
        if pair.front is None or pair.back is None:
            continue
        difference = pair.front - pair.back
        delta_front_optical = (rotation.T @ (difference * [-1, -1, 1])) * [-1, 1, 1]
        candidates.append((pair, float(delta_front_optical[2]), float(np.linalg.norm(difference))))
    return candidates


def select_examples(candidates):
    median = np.median([abs(dz) for _, dz, _ in candidates])
    typical = min(candidates, key=lambda row: abs(abs(row[1]) - median))
    extremes = []
    for row in sorted(candidates, key=lambda item: abs(item[1]), reverse=True):
        if all(abs(row[0].stamp_ns - p.stamp_ns) >= MIN_SEPARATION_NS
               for p, _, _ in extremes):
            extremes.append(row)
        if len(extremes) == 2:
            break
    examples = [("Gần trung vị |dZ|", typical)]
    examples.extend(
        (f"Lệch Z lớn #{i}", row) for i, row in enumerate(extremes, 1)
        if row[0].stamp_ns != typical[0].stamp_ns
    )
    return examples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    parser.add_argument("--no-overlay", action="store_true")
    args = parser.parse_args()

    bag, repo = args.bag.expanduser(), args.repo.expanduser()
    try:
        from ur3_pose_tracking_3d.node import JOINT_IDS

        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        pair = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        print(f"Đang đọc {bag.name} ...", flush=True)
        counts, pairs = load_pairs(bag, pair, base)
        candidates = residuals(pairs, base)
        if not candidates:
            raise ValueError("Không có cặp nào cùng có tọa độ khớp ID 16.")

        origin = pairs[0].stamp_ns
        chosen = select_examples(candidates)
        selected = [row[0] for _, row in chosen]
        targets = {
            "front": {p.stamp_ns for p in selected},
            "back": {p.back_stamp_ns for p in selected},
        }
        absolute_z = [abs(z) * 1000 for _, z, _ in candidates]
        distances = [norm * 1000 for _, _, norm in candidates]
        lines = [
            f"Bag: {bag.name}; bản tin khung xương FRONT/BACK {counts[0]}/{counts[1]}",
            f"Cặp ghép {len(pairs)}, cùng có ID 16 {len(candidates)}",
            f"Khoảng cách 3D: trung vị {np.median(distances):.1f} mm, P90 {np.percentile(distances,90):.1f} mm",
            f"|dZ| trong hệ quang học FRONT: trung vị {np.median(absolute_z):.1f} mm, "
            f"P90 {np.percentile(absolute_z,90):.1f} mm, max {max(absolute_z):.1f} mm",
            "dZ = Z(FRONT) − Z(BACK sau khi đổi sang hệ quang học FRONT).",
        ]

        print("Đang đối chiếu ROI depth trùng stamp ...", flush=True)
        samples, info_per_camera = capture(bag, targets)
        indexes = {WRIST_ID: list(JOINT_IDS).index(WRIST_ID)}
        for name, (p, dz, norm) in chosen:
            elapsed = (p.stamp_ns - origin) / 1e9
            dt_ms = abs(p.stamp_ns - p.back_stamp_ns) / 1e6
            lines.append(
                f"{name} | {elapsed:.3f} s | dZ {dz*1000:+.1f} mm | "
                f"lệch 3D {norm*1000:.1f} mm | lệch stamp {dt_ms:.1f} ms"
            )
            for camera, stamp in (("front", p.stamp_ns), ("back", p.back_stamp_ns)):
                records = samples[camera].get(stamp, {})
                xyz = read_xyz(records.get("pose"), indexes).get(WRIST_ID)
                if xyz is None:
                    lines.append(f"  {camera.upper()}: thiếu tọa độ ID 16")
                    continue
                info = records.get("info", info_per_camera[camera].get("first"))
                detail = depth_description(xyz, records.get("depth"), info, "info" in records)
                lines.append(f"  {camera.upper()}: Z gốc {xyz[2]:.3f} m | {detail}")

        result = "\n".join(lines) + "\n"
        (bag.parent / "16_doi_chieu_depth_front.txt").write_text(result, encoding="utf-8")
        print(result, end="", flush=True)
        if not args.no_overlay:
            path = bag.parent / "16_overlay_depth_front.png"
            save_overlays(bag, path, selected, origin)
            print(f"Đã lưu ảnh: {path}")
    except (OSError, ImportError, KeyError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra depth: {exc}\n")


if __name__ == "__main__":
    main()
