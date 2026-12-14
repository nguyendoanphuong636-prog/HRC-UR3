"""Check recorded wrist occlusion cycles and compare FRONT reacquisition rules."""

import argparse
import json
from pathlib import Path

from UR3_kiem_tra_front_bat_lai import (
    GAP_LIMIT_NS, WINDOW_NS, back_to_front, confirm_front, load_pairs,
    save_overlays, select_source, step_mm,
)
from UR3_so_sanh_lam_muot import write_csv

DEFAULT_BAG = (Path.home() / "ur3_experiment_data/bao_cao_20261214"
               / "12_ba_chu_ky_che_khuat_20261214_192639")
MIN_BACK_RUN_NS = 1_000_000_000


def back_runs(track):
    """Find continuous matched samples selected from BACK for at least one second."""
    runs = []
    start = None
    for i, sample in enumerate(track):
        gap = i and not 0 < sample.stamp_ns - track[i - 1].stamp_ns <= GAP_LIMIT_NS
        if start is not None and (sample.source != "BACK" or gap):
            runs.append((start, i))
            start = None
        if sample.source == "BACK" and start is None:
            start = i
    if start is not None:
        runs.append((start, len(track)))
    return [(a, b) for a, b in runs
            if track[b - 1].stamp_ns - track[a].stamp_ns >= MIN_BACK_RUN_NS]


def common_peak(track, begin):
    anchor = track[begin].stamp_ns
    steps = []
    for i in range(begin, len(track)):
        if track[i].stamp_ns - anchor > WINDOW_NS:
            break
        step = step_mm(track, i)
        if step is not None:
            steps.append(step)
    return max(steps, default=None)


def display_mm(value):
    return f"{value:.1f} mm" if value is not None else "không có mẫu"


def inspect_cycles(pairs):
    raw = [select_source(p) for p in pairs]
    delayed = confirm_front(pairs)
    origin = raw[0].stamp_ns
    runs = back_runs(raw)
    summary = [
        f"ID 16: {len(pairs)} cặp ghép trong 100 ms",
        f"Khớp hợp lệ FRONT: {sum(p.front is not None for p in pairs)}/{len(pairs)}",
        f"Khớp hợp lệ BACK: {sum(p.back is not None for p in pairs)}/{len(pairs)}",
        f"FRONT thiếu, BACK có: {sum(p.front is None and p.back is not None for p in pairs)} cặp",
        f"DIRECT có tọa độ: {sum(p.position is not None for p in raw)}/{len(pairs)}",
        f"Xác nhận FRONT 2 mẫu có tọa độ: {sum(p.position is not None for p in delayed)}/{len(pairs)}",
        f"Đoạn chỉ BACK liên tục ít nhất 1 s: {len(runs)}",
        "Thời gian dưới đây tính từ cặp ghép đầu tiên, không phải từ lúc bấm đồng hồ.",
    ]
    results, pictures = [], []
    for n, (a, b) in enumerate(runs, 1):
        start_s = (raw[a].stamp_ns - origin) / 1e9
        end_s = (raw[b - 1].stamp_ns - origin) / 1e9
        summary.append(f"Đoạn {n}: {start_s:.3f}–{end_s:.3f} s, FRONT thiếu {b-a} cặp")
        has_return = (b < len(raw) and raw[b].source == "FRONT"
                      and step_mm(raw, b) is not None)
        if not has_return:
            summary.append("  Chưa có lần quay về FRONT ngay sau đoạn BACK.")
            results.append((n, start_s, end_s, b-a, None, None, None, None))
            pictures.append((n, [pairs[(a + b) // 2], pairs[b - 1]]))
            continue

        anchor = raw[b].stamp_ns
        return_s = (anchor - origin) / 1e9
        candidate = back_to_front(delayed, b)
        delay = None
        if candidate is not None and delayed[candidate].stamp_ns <= anchor + WINDOW_NS:
            delay = (delayed[candidate].stamp_ns - anchor) / 1e6
        direct_peak = common_peak(raw, b)
        delayed_peak = common_peak(delayed, b)
        delay_text = f"{delay:.1f} ms" if delay is not None else "chưa đổi trong 600 ms"
        summary.append(f"  DIRECT quay lại FRONT tại {return_s:.3f} s; xác nhận 2 mẫu chờ thêm {delay_text}")
        summary.append(f"  Đỉnh trong cùng 600 ms: DIRECT {display_mm(direct_peak)}, "
                       f"xác nhận 2 mẫu {display_mm(delayed_peak)}")
        results.append((n, start_s, end_s, b-a, return_s, delay, direct_peak, delayed_peak))
        indices = sorted({(a + b) // 2, b - 1, b, min(b + 1, len(pairs) - 1)})
        pictures.append((n, [pairs[i] for i in indices]))
    return summary, results, pictures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    parser.add_argument("--no-overlay", action="store_true")
    args = parser.parse_args()
    bag, repo = args.bag.expanduser(), args.repo.expanduser()
    if not (bag / "metadata.yaml").is_file():
        parser.exit(1, f"Không tìm thấy {bag / 'metadata.yaml'}\n")
    try:
        pair = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        print(f"Đang đọc {bag.name} ...", flush=True)
        counts, pairs = load_pairs(bag, pair, base)
        if not pairs:
            parser.exit(1, "Không có cặp FRONT/BACK nào ghép được trong 100 ms.\n")
        summary, rows, pictures = inspect_cycles(pairs)
        summary.insert(0, f"Bag: {bag.name}; bản tin FRONT/BACK: {counts[0]}/{counts[1]}")
        summary.append("Các đoạn trên phát hiện theo dữ liệu 3D. Dùng overlay để xác nhận thao tác che thực tế.")
        summary = "\n".join(summary) + "\n"
        (bag.parent / "12_kiem_tra_ba_chu_ky.txt").write_text(summary, encoding="utf-8")
        write_csv(bag.parent / "12_so_sanh_ba_chu_ky.csv",
                  ("run", "start_s", "end_s", "back_only_pairs", "front_return_s",
                   "confirmation_delay_ms", "direct_peak_mm", "confirmed_peak_mm"), rows)
        print(summary, end="", flush=True)
        if not args.no_overlay:
            for index, selected in pictures:
                filename = bag.parent / f"12_overlay_chu_ky_{index:02d}.png"
                print(f"Đang trích ảnh: {filename.name}", flush=True)
                save_overlays(bag, filename, selected, pairs[0].stamp_ns)
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất bước 12: {exc}\n")


if __name__ == "__main__":
    main()
