"""Evaluate an image-region filter before confidence fusion in the bag-20 replay."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_chan_doan_cap_lech_bag20 import DEFAULT_BAG, TORSO_IDS
from UR3_lam_muot_khi_doi_nguon import step_mm
from UR3_so_sanh_do_tin_cay_bag20 import summarize, wrist_score
from UR3_so_sanh_lam_muot import WRIST_ID, displacement_mm, load_pairs, select_source

CAMERAS = ("front", "back")
FRONT_MIN_Y = 0.46
BACK_MIN_Y = 0.36
CHECK_SECONDS = (3.061, 3.191, 4.435, 12.962, 30.770)


def torso_y(payload):
    if not payload["detected"]:
        return None
    positions = {}
    for point in payload["landmarks"]:
        joint_id = point["id"]
        if joint_id not in TORSO_IDS:
            continue
        x, y = float(point["x_norm"]), float(point["y_norm"])
        visibility, presence = float(point["visibility"]), float(point["presence"])
        if (0 <= x <= 1 and 0 <= y <= 1 and 0.55 <= visibility <= 1 and 0.50 <= presence <= 1):
            positions[joint_id] = y
    return float(np.median(list(positions.values()))) if len(positions) >= 2 else None


def read_landmarks(bag, frames, *, wrist_id=WRIST_ID):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    topics = {f"/kinect_{camera}/pose2d/landmarks_json": i for i, camera in enumerate(CAMERAS)}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    anchors, scores, counts = [{}, {}], [{}, {}], [0, 0]
    while reader.has_next():
        topic, data, _ = reader.read_next()
        camera = topics[topic]
        payload = json.loads(deserialize_message(data, String).data)
        if payload["schema"] != "research_pose2d_v1" or payload["frame_id"] != frames[camera]:
            continue
        seconds, ns = int(payload["stamp_sec"]), int(payload["stamp_nanosec"])
        if seconds < 0 or not 0 <= ns < 10**9:
            continue
        stamp = seconds * 10**9 + ns
        anchors[camera][stamp] = torso_y(payload)
        score = wrist_score(payload, wrist_id=wrist_id)
        if score is not None:
            scores[camera][stamp] = score
        counts[camera] += 1
    return anchors, scores, counts


def gate(pairs, anchors, min_y, *, wrist_id=WRIST_ID):
    gated, decisions = [], []
    for pair in pairs:
        points, status = [], []
        for i, (point, stamp) in enumerate(
            ((pair.front, pair.stamp_ns), (pair.back, pair.back_stamp_ns))
        ):
            y = anchors[i].get(stamp)
            if point is None:
                label = f"thiếu ID {wrist_id} 3D"
            elif y is None:
                label = "thiếu điểm thân"
            elif y < min_y[i]:
                label = "ngoài vùng"
            else:
                label = "giữ"
            status.append((y, label))
            points.append(point if label == "giữ" else None)
        decisions.append(status)
        gated.append(pair._replace(front=points[0], back=points[1]))
    return gated, decisions


def overview(label, pairs):
    positions = [select_source(pair) for pair in pairs]
    same_pair_gaps = [displacement_mm(p.front, p.back) for p in pairs
                      if p.front is not None and p.back is not None]
    steps = [step for i in range(1, len(positions))
             if (step := step_mm(positions, i)) is not None]
    coverage = sum(sample.position is not None for sample in positions)
    divergent = sum(gap > 200 for gap in same_pair_gaps)
    maximum = f"{max(steps):.1f} mm" if steps else "thiếu mẫu"
    return (f"{label}: có tọa độ {coverage}/{len(pairs)}, có cả hai {len(same_pair_gaps)}, "
            f"lệch trên 200 mm {divergent}/{len(same_pair_gaps)}, bước DIRECT lớn nhất {maximum}.")


def analyze(pairs, anchors, scores, min_y):
    filtered, status = gate(pairs, anchors, min_y)
    lines = [
        f"Vùng thử nghiệm: y thân tối thiểu FRONT/BACK {min_y[0]:.2f}/{min_y[1]:.2f}.",
        overview("Trước lọc", pairs),
        overview("Sau lọc", filtered),
    ]
    for i, camera in enumerate(CAMERAS):
        labels = [row[i][1] for row in status]
        lines.append(
            f"{camera.upper()}: giữ {labels.count('giữ')}, ngoài vùng {labels.count('ngoài vùng')}, "
            f"thiếu điểm thân {labels.count('thiếu điểm thân')}, thiếu ID 16 3D {labels.count('thiếu ID 16 3D')}."
        )

    origin = pairs[0].stamp_ns
    for target in CHECK_SECONDS:
        index = min(range(len(pairs)), key=lambda i: abs((pairs[i].stamp_ns - origin) / 1e9 - target))
        elapsed = (pairs[index].stamp_ns - origin) / 1e9
        if abs(elapsed - target) > 0.050:
            continue
        details = []
        for camera, (y, decision) in zip(CAMERAS, status[index]):
            y_label = f"{y:.3f}" if y is not None else "thiếu"
            details.append(f"{camera.upper()} y={y_label} ({decision})")
        lines.append(f"{elapsed:.3f} s | " + " | ".join(details))

    valid_scores = any(
        p.front is not None and p.back is not None
        and (front := scores[0].get(p.stamp_ns)) is not None
        and (back := scores[1].get(p.back_stamp_ns)) is not None
        and front + back > 0
        for p in filtered
    )
    if valid_scores:
        lines.extend(("", "So bốn phương án sau khi lọc vùng:", summarize(filtered, scores).strip()))
    else:
        lines.append("Sau lọc chưa có cặp nào đủ cả hai tọa độ và hai điểm tin cậy.")
    lines.append("Vùng được ước lượng từ overlay của bag 20. Đây là kiểm tra hồi cứu trên cùng lượt ghi.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--front-min-y", type=float, default=FRONT_MIN_Y)
    parser.add_argument("--back-min-y", type=float, default=BACK_MIN_Y)
    args = parser.parse_args()
    min_y = args.front_min_y, args.back_min_y
    if not all(0 <= bound < 1 for bound in min_y):
        parser.error("Giới hạn y phải thuộc [0, 1).")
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
        anchors, scores, counts = read_landmarks(bag, (pair["target_frame"], pair["source_frame"]))
        if not all(counts):
            raise ValueError("Thiếu landmarks JSON hợp lệ ở ít nhất một camera.")
        result = analyze(pairs, anchors, scores, min_y)
        output = bag.parent / "22_thu_loc_vung_bag20.txt"
        output.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra: {exc}\n")


if __name__ == "__main__":
    main()
