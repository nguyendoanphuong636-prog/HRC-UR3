"""Compare both rules at the three candidate return times found in bag 12."""

import argparse
import json
from pathlib import Path

from UR3_kiem_tra_ba_chu_ky import DEFAULT_BAG, common_peak, display_mm
from UR3_kiem_tra_front_bat_lai import (
    WINDOW_NS, confirm_front, load_pairs, save_overlays, select_source, step_mm,
)
from UR3_so_sanh_lam_muot import write_csv

RETURN_TIMES_S = (20.734, 37.017, 56.833)
ANCHOR_TOLERANCE_S = 0.010


def compare_returns(pairs):
    raw = [select_source(p) for p in pairs]
    confirmed = confirm_front(pairs)
    origin = raw[0].stamp_ns
    transitions = [
        i for i in range(1, len(raw))
        if raw[i-1].source == "BACK" and raw[i].source == "FRONT"
        and step_mm(raw, i) is not None
    ]
    if not transitions:
        raise ValueError("Không tìm được bước BACK → FRONT liền kề trong bag.")

    output, report, frames = [], [], []
    for occurrence, target in enumerate(RETURN_TIMES_S, 1):
        target_ns = origin + round(target * 1e9)
        i = min(transitions, key=lambda j: abs(raw[j].stamp_ns - target_ns))
        t = (raw[i].stamp_ns - origin) / 1e9
        if abs(t - target) > ANCHOR_TOLERANCE_S:
            report.append(f"Lượt {occurrence}: không thấy bước BACK → FRONT tại {target:.3f} s.")
            continue

        end_ns = raw[i].stamp_ns + WINDOW_NS
        indices = [j for j in range(i, len(raw)) if raw[j].stamp_ns <= end_ns]
        report.append(f"Lượt {occurrence}, DIRECT bắt lại {t:.3f} s, cửa sổ chung {len(indices)} cặp.")
        for name, trajectory in (("DIRECT", raw), ("CONFIRM2", confirmed)):
            peak = common_peak(trajectory, i)
            recovered = next((j for j in indices if trajectory[j].source == "FRONT"), None)
            delay_ms = None
            first_step = None
            already_front = recovered == i and trajectory[i - 1].source == "FRONT"
            if recovered is not None:
                delay_ms = (trajectory[recovered].stamp_ns - raw[i].stamp_ns) / 1e6
                if trajectory[recovered - 1].source != "FRONT":
                    first_step = step_mm(trajectory, recovered)
            valid = sum(trajectory[j].position is not None for j in indices)
            delay_label = (
                "đã dùng FRONT trước mốc" if already_front
                else f"chờ thêm {delay_ms:.1f} ms" if delay_ms is not None
                else "chưa dùng FRONT trong cửa sổ"
            )
            report.append(f"  {name}: {delay_label}, bước lúc đổi {display_mm(first_step)}, "
                          f"đỉnh chung {display_mm(peak)}, có tọa độ {valid}/{len(indices)}")
            output.append((occurrence, t, name, delay_ms, first_step, peak, valid, len(indices)))
        frames.append((occurrence, [pairs[j] for j in range(i - 1, min(i + 3, len(pairs)))]))
    return report, output, frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    parser.add_argument("--no-overlay", action="store_true")
    args = parser.parse_args()
    bag, repo = args.bag.expanduser(), args.repo.expanduser()
    try:
        pair = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        print(f"Đang đọc {bag.name} ...", flush=True)
        _, pairs = load_pairs(bag, pair, base)
        if not pairs:
            raise ValueError("Không có cặp ghép được trong 100 ms.")
        lines, rows, frames = compare_returns(pairs)
        report = "\n".join(lines) + "\n"
        (bag.parent / "13_so_sanh_ba_lan_front_bat_lai.txt").write_text(report, encoding="utf-8")
        write_csv(bag.parent / "13_so_sanh_ba_lan_front_bat_lai.csv",
                  ("return", "anchor_s", "method", "delay_ms", "first_switch_step_mm",
                   "common_peak_mm", "valid_pairs", "total_pairs"), rows)
        print(report, end="", flush=True)
        if not args.no_overlay:
            for occurrence, selected in frames:
                path = bag.parent / f"13_overlay_front_bat_lai_{occurrence:02d}.png"
                print(f"Đang trích ảnh: {path.name}", flush=True)
                save_overlays(bag, path, selected, pairs[0].stamp_ns)
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất bước 13: {exc}\n")


if __name__ == "__main__":
    main()
