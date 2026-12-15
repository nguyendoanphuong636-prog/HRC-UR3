"""Compare wrist fusion with 2D confidence recorded in a bag 20 trial."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_kiem_tra_ba_chu_ky import back_runs
from UR3_lam_muot_khi_doi_nguon import WINDOW_NS, step_mm
from UR3_so_sanh_lam_muot import Sample, WRIST_ID, load_pairs, select_source
from UR3_so_sanh_trung_binh_bag17 import describe, merged_track

DEFAULT_FOLDER = Path.home() / "ur3_experiment_data/bao_cao_20261214"
BAG_PATTERN = "20_che_khuat_co_do_tin_cay_*"


def wrist_score(payload, *, wrist_id=WRIST_ID):
    if not payload["detected"]:
        return None
    for landmark in payload["landmarks"]:
        if landmark["id"] != wrist_id:
            continue
        visibility = float(landmark["visibility"])
        presence = float(landmark["presence"])
        if 0 <= visibility <= 1 and 0 <= presence <= 1:
            return visibility * presence
    return None


def read_scores(bag, frames):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    topics = [f"/kinect_{name}/pose2d/landmarks_json" for name in ("front", "back")]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    counts, invalid = [0, 0], [0, 0]
    scores = [{}, {}]
    while reader.has_next():
        topic, data, _ = reader.read_next()
        camera = topics.index(topic)
        counts[camera] += 1
        try:
            payload = json.loads(deserialize_message(data, String).data)
            if payload["schema"] != "research_pose2d_v1" or payload["frame_id"] != frames[camera]:
                raise ValueError("Schema hoặc frame không khớp")
            seconds = int(payload["stamp_sec"])
            nanoseconds = int(payload["stamp_nanosec"])
            if seconds < 0 or not 0 <= nanoseconds < 10**9:
                raise ValueError("Dấu thời gian không hợp lệ")
            score = wrist_score(payload)
        except (KeyError, ValueError, TypeError, OverflowError):
            invalid[camera] += 1
            continue
        if score is not None:
            scores[camera][seconds * 10**9 + nanoseconds] = score
    return counts, invalid, scores


def confidence_tracks(pairs, scores, raw, averages):
    selected, weighted = [], []
    overlap = []
    for pair, direct, mean in zip(pairs, raw, averages):
        if pair.front is None or pair.back is None:
            selected.append(direct)
            weighted.append(direct)
            continue

        qf = scores[0].get(pair.stamp_ns)
        qb = scores[1].get(pair.back_stamp_ns)
        disagreement = float(np.linalg.norm(pair.front - pair.back)) * 1000
        usable = qf is not None and qb is not None and qf + qb > 0
        overlap.append((pair.stamp_ns, disagreement, qf, qb, usable))
        if not usable:
            selected.append(direct)
            weighted.append(mean)
            continue

        choice = direct if qf >= qb else Sample(pair.stamp_ns, "BACK", pair.back)
        point = (qf * pair.front + qb * pair.back) / (qf + qb)
        selected.append(choice)
        weighted.append(Sample(pair.stamp_ns, "BOTH", point))
    return selected, weighted, overlap


def reacquisition(raw):
    runs = back_runs(raw)
    if not runs:
        return None
    _, end = max(runs, key=lambda run: raw[run[1] - 1].stamp_ns - raw[run[0]].stamp_ns)
    if end < len(raw) and raw[end].source == "FRONT" and step_mm(raw, end) is not None:
        return end
    return None


def summarize(pairs, scores):
    raw = [select_source(pair) for pair in pairs]
    means = merged_track(pairs, max_merge_dist=float("inf"))
    selected, weighted, overlap = confidence_tracks(pairs, scores, raw, means)
    usable = sum(row[4] for row in overlap)
    if not usable:
        raise ValueError("Không có cặp nào vừa đủ hai tọa độ vừa đủ hai điểm tin cậy cùng stamp.")
    lines = [f"ID {WRIST_ID} | {len(pairs)} cặp trong 100 ms",
             f"Cùng có tọa độ 3D: {len(overlap)}. Dùng được hai điểm tin cậy: {usable}/{len(overlap)}."]
    if usable < len(overlap):
        lines.append(f"Thiếu trọng số ở {len(overlap) - usable} cặp hai nguồn. "
                     "Phép chọn nguồn quay về DIRECT, phép lấy trọng số quay về trung bình cộng.")

    origin = pairs[0].stamp_ns
    event = reacquisition(raw)
    if event is not None:
        lines.append(f"FRONT quay lại sau đoạn chỉ BACK dài nhất: {(raw[event].stamp_ns - origin) / 1e9:.3f} s.")
    tracks = (
        ("DIRECT", raw),
        ("Trung bình cộng", means),
        ("Chọn điểm tin cậy 2D cao hơn", selected),
        ("Trung bình theo điểm tin cậy 2D", weighted),
    )
    for label, track in tracks:
        count = sum(sample.position is not None for sample in track)
        steps = [(i, distance) for i in range(1, len(track))
                 if (distance := step_mm(track, i)) is not None]
        values = [distance for _, distance in steps]
        maximum = f", max {max(values):.1f} mm" if values else ""
        lines.append(f"{label}: có tọa độ {count}/{len(track)} | {describe(values)}{maximum}")
        if event is not None:
            window = [distance for i, distance in steps
                      if i >= event and track[i].stamp_ns <= track[event].stamp_ns + WINDOW_NS]
            lines.append(f"  Bước lúc FRONT quay lại {step_mm(track, event):.1f} mm | "
                         f"đỉnh trong 600 ms {max(window):.1f} mm (n={len(window)})")

    divergent = sorted((row for row in overlap if row[1] > 200), key=lambda row: row[1], reverse=True)
    lines.append(f"Cặp hai nguồn lệch trên 200 mm: {len(divergent)}/{len(overlap)}.")
    for stamp, distance, qf, qb, _ in divergent[:5]:
        front = f"{qf:.3f}" if qf is not None else "thiếu"
        back = f"{qb:.3f}" if qb is not None else "thiếu"
        lines.append(f"  {(stamp - origin) / 1e9:.3f} s | lệch {distance:.1f} mm "
                     f"| điểm FRONT {front} | điểm BACK {back}")
    lines.append("Điểm = visibility × presence. So độ liên tục và độ phủ. Cần depth hoặc tham chiếu để kiểm tra độ chính xác 3D.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path)
    args = parser.parse_args()

    try:
        bag = args.bag
        if bag is None:
            bag = max((path for path in DEFAULT_FOLDER.glob(BAG_PATTERN) if path.is_dir()), default=None)
        if bag is None or not (bag.expanduser() / "metadata.yaml").is_file():
            raise ValueError("Chưa thấy metadata.yaml của bag 20. Hãy chờ lượt ghi kết thúc hoặc truyền --bag.")
        bag = bag.expanduser()
        pair = json.loads(Path("tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads(Path(
            "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json"
        ).read_text())
        print(f"Đang đọc {bag.name} ...", flush=True)
        counts, invalid, scores = read_scores(bag, (pair["target_frame"], pair["source_frame"]))
        header = (f"Bản tin landmarks_json FRONT/BACK: {counts[0]}/{counts[1]}\n"
                  f"Bản tin lỗi schema, frame hoặc dấu thời gian FRONT/BACK: {invalid[0]}/{invalid[1]}\n")
        print(header, end="", flush=True)
        if not all(counts):
            raise ValueError("Bag thiếu dữ liệu landmarks_json của ít nhất một camera.")
        _, pairs = load_pairs(bag, pair, base)
        if not pairs:
            raise ValueError("Không có cặp khung xương trong 100 ms.")
        analysis = summarize(pairs, scores)
        output = bag.parent / f"{bag.name}_so_sanh.txt"
        output.write_text(header + analysis, encoding="utf-8")
        print(analysis, end="")
        print(f"Đã lưu: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất kiểm tra: {exc}\n")


if __name__ == "__main__":
    main()
