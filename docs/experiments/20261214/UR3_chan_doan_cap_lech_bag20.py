"""Inspect synchronized overlays and raw depths at bag-20 wrist disagreements."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_chan_doan_lech_hai_camera import capture, depth_description, in_base_link, read_xyz
from UR3_kiem_tra_front_bat_lai import save_overlays
from UR3_lam_muot_khi_doi_nguon import step_mm
from UR3_so_sanh_do_tin_cay_bag20 import DEFAULT_FOLDER, read_scores
from UR3_so_sanh_lam_muot import WRIST_ID, displacement_mm, load_pairs, select_source

DEFAULT_BAG = DEFAULT_FOLDER / "20_che_khuat_co_do_tin_cay_20261214_202825"
TORSO_IDS = (11, 12, 23, 24)
JOINTS = (15, WRIST_ID, *TORSO_IDS)


def choose_frames(pairs):
    labels = {}

    def add(index, label):
        labels.setdefault(index, []).append(label)

    shared = [(i, displacement_mm(p.front, p.back)) for i, p in enumerate(pairs)
              if p.front is not None and p.back is not None]
    nearby = [(i, gap) for i, gap in shared if gap <= 200]
    if nearby:
        median = np.median([gap for _, gap in nearby])
        index, _ = min(nearby, key=lambda item: abs(item[1] - median))
        add(index, "Đối chứng cặp gần nhau")

    midpoint = (pairs[0].stamp_ns + pairs[-1].stamp_ns) // 2
    early = [(i, gap) for i, gap in shared if gap > 200 and pairs[i].stamp_ns < midpoint]
    late = [(i, gap) for i, gap in shared if gap > 200 and pairs[i].stamp_ns >= midpoint]
    for group, label in ((early, "Lệch lớn nhất nửa đầu"), (late, "Lệch lớn nhất nửa sau")):
        if group:
            index, _ = max(group, key=lambda item: item[1])
            add(index, label)

    raw = [select_source(pair) for pair in pairs]
    largest = max(((step, i) for i in range(1, len(raw))
                   if (step := step_mm(raw, i)) is not None), default=None)
    if largest is not None:
        distance, index = largest
        add(index - 1, f"Trước bước DIRECT lớn nhất ({distance:.1f} mm)")
        add(index, f"Sau bước DIRECT lớn nhất ({distance:.1f} mm)")
    return dict(sorted(labels.items()))


def joint_gap(front, back, front_id, back_id):
    if front_id not in front or back_id not in back:
        return "thiếu"
    return f"{displacement_mm(front[front_id], back[back_id]):.1f} mm"


def describe_samples(pairs, examples, data, info, scores, pair_config, base_config, joint_ids):
    indices = {jid: list(joint_ids).index(jid) for jid in JOINTS}
    origin = pairs[0].stamp_ns
    lines = []
    for index, labels in examples.items():
        pair = pairs[index]
        relative_s = (pair.stamp_ns - origin) / 1e9
        skew_ms = abs(pair.stamp_ns - pair.back_stamp_ns) / 1e6
        source = select_source(pair).source
        lines.append(f"{' / '.join(labels)} | {relative_s:.3f} s | lệch stamp {skew_ms:.1f} ms "
                     f"| DIRECT: {source}")
        common = {}
        for camera_index, (camera, stamp) in enumerate(
            (("front", pair.stamp_ns), ("back", pair.back_stamp_ns))
        ):
            records = data[camera].get(stamp, {})
            raw = read_xyz(records.get("pose"), indices)
            common[camera] = {
                jid: in_base_link(xyz, camera, pair_config, base_config) for jid, xyz in raw.items()
            }
            score = scores[camera_index].get(stamp)
            score_label = f"{score:.3f}" if score is not None else "thiếu"
            wrist = raw.get(WRIST_ID)
            if wrist is None:
                lines.append(f"  {camera.upper()}: thiếu ID {WRIST_ID} 3D | điểm 2D {score_label}")
                continue
            depth_info = records.get("info", info[camera].get("first"))
            depth = depth_description(wrist, records.get("depth"), depth_info, "info" in records)
            x, y, z = wrist
            lines.append(f"  {camera.upper()}: XYZ quang học ({x:.3f}, {y:.3f}, {z:.3f}) m "
                         f"| điểm 2D {score_label} | {depth}")

        front, back = common["front"], common["back"]
        lines.append(f"  Khoảng cách trong base_link: ID 16–16 {joint_gap(front, back, 16, 16)} "
                     f"| 15–15 {joint_gap(front, back, 15, 15)} "
                     f"| 16–15 {joint_gap(front, back, 16, 15)} "
                     f"| 15–16 {joint_gap(front, back, 15, 16)}")
        torso = ", ".join(f"ID {jid}: {joint_gap(front, back, jid, jid)}" for jid in TORSO_IDS)
        lines.append(f"  Vai và hông trong base_link: {torso}")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--no-overlay", action="store_true")
    args = parser.parse_args()
    bag = args.bag.expanduser()
    try:
        from ur3_pose_tracking_3d.node import JOINT_IDS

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
        examples = choose_frames(pairs)
        if not examples:
            raise ValueError("Không tìm được cặp có tọa độ để đối chiếu.")
        _, _, scores = read_scores(bag, (pair["target_frame"], pair["source_frame"]))
        selected = [pairs[i] for i in examples]
        targets = {
            "front": {p.stamp_ns for p in selected},
            "back": {p.back_stamp_ns for p in selected},
        }
        print(f"Đang đọc depth, CameraInfo và khung xương tại {len(selected)} cặp ...", flush=True)
        data, info = capture(bag, targets)
        lines = [f"Bag: {bag.name} | ghép được {len(pairs)} cặp"]
        lines.extend(describe_samples(pairs, examples, data, info, scores, pair, base, JOINT_IDS))
        result = "\n".join(lines) + "\n"
        output = bag.parent / f"{bag.name}_chan_doan_cap_lech.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="", flush=True)
        print(f"Đã lưu: {output}", flush=True)
        if not args.no_overlay:
            image = bag.parent / "21_overlay_cap_lech_bag20.png"
            save_overlays(bag, image, selected, pairs[0].stamp_ns)
            print(f"Đã lưu ảnh: {image}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất chẩn đoán: {exc}\n")


if __name__ == "__main__":
    main()
