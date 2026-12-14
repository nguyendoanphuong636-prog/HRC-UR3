"""Inspect occlusion and depth at FRONT reacquisition in bag 17."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_chan_doan_lech_hai_camera import capture, depth_description, read_xyz
from UR3_kiem_tra_ba_chu_ky import back_runs
from UR3_kiem_tra_front_bat_lai import (
    load_pairs, save_overlays, select_source, step_mm, summarize,
)

DEFAULT_BAG = (Path.home() / "ur3_experiment_data/bao_cao_20261214"
               / "17_mot_chu_ky_che_khuat_20261214_200600")
WRIST_ID = 16


def describe_phases(pairs, times):
    lines = ["Các khoảng thời gian dự kiến, tính từ cặp ghép đầu:"]
    for label, lo, hi in (
        ("Nhìn rõ đầu lượt", 0, 8), ("Che FRONT", 8, 16), ("Mở lại", 16, float("inf"))
    ):
        rows = [p for p, elapsed in zip(pairs, times) if lo <= elapsed < hi]
        both = sum(p.front is not None and p.back is not None for p in rows)
        back_only = sum(p.front is None and p.back is not None for p in rows)
        front_only = sum(p.front is not None and p.back is None for p in rows)
        neither = len(rows) - both - back_only - front_only
        lines.append(f"  {label}: {len(rows)} cặp | cả hai {both} | FRONT riêng {front_only} | "
                     f"BACK bù {back_only} | thiếu cả hai {neither}")
    return lines


def find_occlusion(track, times):
    runs = back_runs(track)
    if not runs:
        return None

    def overlap(run):
        start, end = run
        lo, hi = times[start], times[end - 1]
        return max(0, min(hi, 16) - max(lo, 8))

    selected = max(runs, key=overlap)
    return selected if overlap(selected) > 0 else None


def select_frames(pairs, raw, times, lines):
    def nearest(seconds):
        return min(range(len(times)), key=lambda i: abs(times[i] - seconds))

    result = {"Đối chứng": nearest(4.0)}
    selected = find_occlusion(raw, times)
    if selected is None:
        lines.append("Không thấy đoạn BACK riêng liên tục >=1 s chồng lên khoảng 8–16 s.")
        result["Giữa khoảng dự kiến che"] = nearest(12.0)
        result["Sau khoảng dự kiến che"] = nearest(22.0)
        return result

    start, end = selected
    result["Đoạn chỉ BACK"] = (start + end - 1) // 2
    lines.append(f"Đoạn ứng viên che: {times[start]:.3f}–{times[end-1]:.3f} s, "
                 f"{end-start} cặp FRONT thiếu và BACK có.")
    first = next((i for i in range(end, len(pairs)) if pairs[i].front is not None), None)
    if first is None:
        lines.append("Sau đoạn ứng viên, không còn mẫu ghép có tọa độ FRONT.")
        return result
    missing = sum(p.source == "MISSING" for p in raw[end:first])
    lines.append(f"FRONT có lại tại {times[first]:.3f} s. Kể từ cuối đoạn trên "
                 f"có {first-end} cặp trung gian, {missing} cặp thiếu cả hai.")
    result["Ngay trước khi FRONT có lại"] = first - 1
    result["FRONT có lại"] = first
    if first+1 < len(pairs):
        result["Mẫu tiếp theo"] = first + 1
    if first > 0 and raw[first-1].source == "BACK" and step_mm(raw, first) is not None:
        lines.extend(summarize(pairs, raw, first))
    else:
        lines.append("Lần có lại này không phải bước BACK → FRONT liền kề đủ điều kiện đo độ nhảy.")
    return result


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
        if not pairs:
            raise ValueError("Không có cặp ghép được trong 100 ms.")
        origin = pairs[0].stamp_ns
        times = [(p.stamp_ns - origin)/1e9 for p in pairs]
        raw = [select_source(p) for p in pairs]
        lines = [f"Bag: {bag.name}; bản tin FRONT/BACK {counts[0]}/{counts[1]}; cặp ghép {len(pairs)}"]
        lines.extend(describe_phases(pairs, times))
        selected = select_frames(pairs, raw, times, lines)
        examples = [pairs[i] for i in selected.values()]
        targets = {
            "front": {p.stamp_ns for p in examples},
            "back": {p.back_stamp_ns for p in examples},
        }

        print("Đang đối chiếu vùng depth của các mẫu đã chọn ...", flush=True)
        data, info = capture(bag, targets)
        wrist_index = {WRIST_ID: list(JOINT_IDS).index(WRIST_ID)}
        for label, p in zip(selected, examples):
            offset_ms = abs(p.stamp_ns - p.back_stamp_ns) / 1e6
            lines.append(f"{label} | {(p.stamp_ns - origin) / 1e9:.3f} s | "
                         f"lệch stamp FRONT/BACK {offset_ms:.1f} ms")
            if p.front is not None and p.back is not None:
                lines.append(f"  Khoảng cách 3D cùng cặp: {1000*np.linalg.norm(p.front-p.back):.1f} mm")
            for camera, stamp in (("front", p.stamp_ns), ("back", p.back_stamp_ns)):
                row = data[camera].get(stamp, {})
                xyz = read_xyz(row.get("pose"), wrist_index).get(WRIST_ID)
                if xyz is None:
                    lines.append(f"  {camera.upper()}: thiếu ID {WRIST_ID}")
                    continue
                detail = depth_description(
                    xyz, row.get("depth"), row.get("info", info[camera].get("first")), "info" in row,
                )
                lines.append(f"  {camera.upper()}: Z gốc {xyz[2]:.3f} m | {detail}")

        result = "\n".join(lines) + "\n"
        (bag.parent / "17_kiem_tra_mot_chu_ky.txt").write_text(result, encoding="utf-8")
        print(result, end="", flush=True)
        if not args.no_overlay:
            output = bag.parent / "17_overlay_che_va_bat_lai.png"
            save_overlays(bag, output, examples, origin)
            print(f"Đã lưu ảnh: {output}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất bước 17: {exc}\n")


if __name__ == "__main__":
    main()
