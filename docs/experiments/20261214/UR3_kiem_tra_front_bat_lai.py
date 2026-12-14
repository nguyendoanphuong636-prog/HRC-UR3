"""Inspect FRONT reacquisition and replay two-frame confirmation on bag 05."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_lam_muot_khi_doi_nguon import (
    BAG05, DEFAULT_FOLDER, WINDOW_NS, event_metrics, load_pairs,
    select_source, step_mm, transition_only,
)
from UR3_so_sanh_lam_muot import GAP_LIMIT_NS, Sample

IMAGE_LIMIT_NS = 70_000_000


def confirm_front(pairs):
    result = []
    front_streak = 0
    for pair in pairs:
        previous = result[-1] if result else None
        if previous is None or not 0 < pair.stamp_ns - previous.stamp_ns <= GAP_LIMIT_NS:
            previous = None
            front_streak = 0
        front_streak = front_streak + 1 if pair.front is not None else 0
        choice = select_source(pair)
        if (previous is not None and previous.source == "BACK"
                and pair.back is not None and front_streak == 1):
            choice = Sample(pair.stamp_ns, "BACK", pair.back)
        result.append(choice)
    return result


def back_to_front(track, start=1):
    return next((i for i in range(max(1, start), len(track))
                 if track[i - 1].source == "BACK" and track[i].source == "FRONT"
                 and step_mm(track, i) is not None), None)


def summarize(pairs, raw, event_index):
    delayed = confirm_front(pairs)
    tracks = {
        "DIRECT": raw,
        "DIRECT + xác nhận 2 mẫu": delayed,
        "FADE300": transition_only(raw),
        "FADE300 + xác nhận 2 mẫu": transition_only(delayed),
    }
    anchor = raw[event_index].stamp_ns
    origin = raw[0].stamp_ns
    report = [f"Mốc FRONT bắt lại của DIRECT: {(anchor - origin) / 1e9:.3f} s từ mẫu ghép đầu"]
    for label, track in tracks.items():
        steps = [step_mm(track, i) for i in range(event_index, len(track))
                 if track[i].stamp_ns <= anchor + WINDOW_NS]
        common_peak = max((x for x in steps if x is not None), default=None)
        peak_label = f"{common_peak:.1f} mm" if common_peak is not None else "không có mẫu"
        n = sum(p.position is not None for p in track)
        switches = sum(
            a.source != b.source and step_mm(track, i) is not None
            for i, (a, b) in enumerate(zip(track, track[1:]), start=1)
        )
        report.append(f"{label}: có vị trí {n}/{len(track)}, số lần đổi {switches}, "
                      f"đỉnh trong cùng cửa sổ 600 ms: {peak_label}")
        i = back_to_front(track, event_index)
        if i is None or track[i].stamp_ns > anchor + WINDOW_NS:
            report.append("  Chưa chuyển về FRONT trong cửa sổ chung.")
            continue
        delay_ms = (track[i].stamp_ns - anchor) / 1e6
        first, peak, complete = event_metrics(track, i)
        note = "" if complete else " (cửa sổ ngắn hơn 600 ms)"
        report.append(f"  Chờ thêm {delay_ms:.1f} ms, bước đầu {first:.1f} mm, "
                      f"đỉnh sau lúc thực sự đổi {peak:.1f} mm{note}")
    return report


def save_overlays(bag, output, selected_pairs, origin):
    import cv2
    import rosbag2_py
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    requested = {
        "front": [p.stamp_ns for p in selected_pairs],
        "back": [p.back_stamp_ns for p in selected_pairs],
    }
    nearest = {"front": {}, "back": {}}
    topics = {f"/kinect_{cam}/pose2d/overlay": cam for cam in requested}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in topics:
            continue
        cam = topics[topic]
        msg = deserialize_message(data, Image)
        stamp = msg.header.stamp
        t = stamp.sec * 10**9 + stamp.nanosec
        for j, wanted in enumerate(requested[cam]):
            dt = abs(t - wanted)
            old = nearest[cam].get(j)
            if dt <= IMAGE_LIMIT_NS and (old is None or dt < old[0]):
                nearest[cam][j] = dt, msg

    bridge = CvBridge()
    displayed = []
    for j, pair in enumerate(selected_pairs):
        panels = []
        for cam in requested:
            match = nearest[cam].get(j)
            if match is None:
                panel = np.zeros((318, 384, 3), dtype=np.uint8)
                offset = "no overlay within 70 ms"
            else:
                dt, msg = match
                panel = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8").copy()
                offset = f"overlay offset {dt / 1e6:.1f} ms"
            valid = "3D OK" if getattr(pair, cam) is not None else "3D missing"
            panel = cv2.copyMakeBorder(panel, 32, 0, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25))
            elapsed = (pair.stamp_ns - origin) / 1e9
            cv2.putText(panel, f"{cam.upper()} {elapsed:.3f}s | {valid}", (6, 13),
                        cv2.FONT_HERSHEY_SIMPLEX, .39, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(panel, offset, (6, 27), cv2.FONT_HERSHEY_SIMPLEX,
                        .39, (200, 220, 255), 1, cv2.LINE_AA)
            panels.append(panel)
        h = max(p.shape[0] for p in panels)
        displayed.append(cv2.hconcat([
            cv2.copyMakeBorder(p, 0, h - p.shape[0], 0, 0, cv2.BORDER_CONSTANT)
            for p in panels
        ]))
    w = max(p.shape[1] for p in displayed)
    panel = cv2.vconcat([
        cv2.copyMakeBorder(p, 0, 0, 0, w - p.shape[1], cv2.BORDER_CONSTANT)
        for p in displayed
    ])
    if not cv2.imwrite(str(output), panel):
        raise OSError(f"Không lưu được ảnh: {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    parser.add_argument("--folder", type=Path, default=DEFAULT_FOLDER)
    args = parser.parse_args()
    repo, folder = args.repo.expanduser(), args.folder.expanduser()
    bag = folder / BAG05
    try:
        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        pair = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        _, pairs = load_pairs(bag, pair, base)
        raw = [select_source(p) for p in pairs]
        event_index = back_to_front(raw)
        if event_index is None:
            raise ValueError("Không thấy sự kiện BACK → FRONT có dữ liệu liền kề trong bag.")
        results = summarize(pairs, raw, event_index)
        results.append("Quy tắc: cần 2 mẫu FRONT liên tiếp để quay lại từ BACK; nếu BACK thiếu, dùng FRONT ngay.")
        report = "\n".join(results) + "\n"
        (folder / "11_xac_nhan_front_hai_mau.txt").write_text(report, encoding="utf-8")
        print(report, end="")
        output = folder / "11_overlay_front_bat_lai.png"
        save_overlays(bag, output, pairs[event_index - 1:event_index + 3], raw[0].stamp_ns)
        print(f"Đã lưu ảnh: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất bước 11: {exc}\n")


if __name__ == "__main__":
    main()
