"""Inspect the largest remaining Kinect disagreements after the bag-20 region filter."""

import argparse
import json
from pathlib import Path

from UR3_chan_doan_cap_lech_bag20 import DEFAULT_BAG, describe_samples
from UR3_chan_doan_lech_hai_camera import capture
from UR3_kiem_tra_front_bat_lai import save_overlays
from UR3_lam_muot_khi_doi_nguon import step_mm
from UR3_so_sanh_lam_muot import displacement_mm, load_pairs, select_source
from UR3_thu_loc_vung_bag20 import gate, read_landmarks

MIN_Y = (0.46, 0.36)


def choose_examples(filtered):
    disagreements = [(displacement_mm(p.front, p.back), i) for i, p in enumerate(filtered)
                     if p.front is not None and p.back is not None]
    examples = {}

    def add(index, label):
        examples.setdefault(index, []).append(label)

    for rank, (gap, i) in enumerate(sorted(disagreements, reverse=True)[:3], start=1):
        if gap > 200:
            add(i, f"Lệch sau lọc #{rank} ({gap:.1f} mm)")

    direct = [select_source(pair) for pair in filtered]
    largest = max(((step, i) for i in range(1, len(direct))
                   if (step := step_mm(direct, i)) is not None), default=None)
    if largest is not None:
        step, i = largest
        add(i - 1, f"Trước bước DIRECT lớn nhất sau lọc ({step:.1f} mm)")
        add(i, f"Sau bước DIRECT lớn nhất sau lọc ({step:.1f} mm)")
    return dict(sorted(examples.items()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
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
        anchors, scores, counts = read_landmarks(bag, (pair["target_frame"], pair["source_frame"]))
        if not all(counts):
            raise ValueError("Thiếu landmarks JSON hợp lệ ở ít nhất một camera.")
        filtered, status = gate(pairs, anchors, MIN_Y)
        examples = choose_examples(filtered)
        if not examples:
            raise ValueError("Không có bước hợp lệ hoặc cặp lệch trên 200 mm để kiểm tra.")

        for i, labels in examples.items():
            front, back = status[i]
            labels.append(f"lọc FRONT: {front[1]}, BACK: {back[1]}")
        selected = [pairs[i] for i in examples]
        targets = {
            "front": {p.stamp_ns for p in selected},
            "back": {p.back_stamp_ns for p in selected},
        }
        print(f"Đang đọc depth và khung xương tại {len(selected)} cặp ...", flush=True)
        data, info = capture(bag, targets)
        lines = [f"Bag: {bag.name} | ngưỡng y FRONT/BACK {MIN_Y[0]:.2f}/{MIN_Y[1]:.2f}",
                 "Tọa độ và nguồn DIRECT dưới đây được in từ bản tin gốc để chẩn đoán."]
        lines.extend(describe_samples(pairs, examples, data, info, scores, pair, base, JOINT_IDS))
        result = "\n".join(lines) + "\n"
        output = bag.parent / "23_chan_doan_sau_loc_bag20.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="", flush=True)
        print(f"Đã lưu: {output}", flush=True)
        overlay = bag.parent / "23_overlay_sau_loc_bag20.png"
        save_overlays(bag, overlay, selected, pairs[0].stamp_ns)
        print(f"Đã lưu ảnh: {overlay}")
    except (OSError, ImportError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra: {exc}\n")


if __name__ == "__main__":
    main()
