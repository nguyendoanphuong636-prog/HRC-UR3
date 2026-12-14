"""Compare direct, continuous EMA, and transition-only smoothing on wrist ID 16."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_so_sanh_lam_muot import (
    BAG04, BAG05, DEFAULT_FOLDER, GAP_LIMIT_NS, Sample, describe,
    displacement_mm, estimate_lag_ms, load_pairs, replay, select_source, write_csv,
)

FADE_NS = 300_000_000
WINDOW_NS = 600_000_000
DIRECTIONS = ("FRONT->BACK", "BACK->FRONT")
METHODS = ("DIRECT", "EMA150", "FADE300")


def transition_only(raw):
    """Cancel the position step progressively for 300 ms from the preceding sample."""
    output = []
    offset = None
    fade_start = 0
    for i, sample in enumerate(raw):
        point = sample.position
        if not i or point is None:
            offset = None
        else:
            previous = output[-1]
            dt = sample.stamp_ns - previous.stamp_ns
            if previous.position is None or not 0 < dt <= GAP_LIMIT_NS:
                offset = None
            elif sample.source != previous.source:
                offset = previous.position - point
                fade_start = previous.stamp_ns
        if offset is not None:
            elapsed = sample.stamp_ns - fade_start
            if elapsed >= FADE_NS:
                offset = None
            else:
                point = point + (1 - elapsed / FADE_NS) * offset
        output.append(Sample(sample.stamp_ns, sample.source, point))
    return output


def compare(raw):
    return {
        "DIRECT": raw,
        "EMA150": replay(raw, 150),
        "FADE300": transition_only(raw),
    }


def step_mm(trajectory, index):
    a, b = trajectory[index - 1:index + 1]
    if a.position is None or b.position is None or not 0 < b.stamp_ns - a.stamp_ns <= GAP_LIMIT_NS:
        return None
    return displacement_mm(a.position, b.position)


def event_metrics(trajectory, index):
    first = step_mm(trajectory, index)
    if first is None:
        return None, None, False
    anchor = trajectory[index]
    peak = first
    for i in range(index + 1, len(trajectory)):
        if trajectory[i].source != anchor.source or (step := step_mm(trajectory, i)) is None:
            break
        elapsed = trajectory[i].stamp_ns - anchor.stamp_ns
        if elapsed > WINDOW_NS:
            return first, peak, True
        peak = max(peak, step)
        if elapsed == WINDOW_NS:
            return first, peak, True
    return first, peak, False


def controlled_rows(pairs):
    rows = []
    for i in range(1, len(pairs)):
        before, after = pairs[i - 1:i + 1]
        if not 0 < after.stamp_ns - before.stamp_ns <= GAP_LIMIT_NS:
            continue
        if any(p is None for p in (before.front, before.back, after.front, after.back)):
            continue
        for source, target in (("FRONT", "BACK"), ("BACK", "FRONT")):
            old = getattr(before, source.lower())
            raw = [Sample(before.stamp_ns, source, old)]
            for pair in pairs[i:]:
                point = getattr(pair, target.lower())
                if point is None or not 0 < pair.stamp_ns - raw[-1].stamp_ns <= GAP_LIMIT_NS:
                    break
                raw.append(Sample(pair.stamp_ns, target, point))
                if pair.stamp_ns - after.stamp_ns >= WINDOW_NS:
                    break
            for method, track in compare(raw).items():
                first, peak, complete = event_metrics(track, 1)
                rows.append((after.stamp_ns, f"{source}->{target}", method, first, peak, complete))
    return rows


def summarize_controls(rows):
    result = []
    for direction in DIRECTIONS:
        for method in METHODS:
            events = [r for r in rows if r[1] == direction and r[2] == method]
            first = [r[3] for r in events if r[3] is not None]
            peaks = [r[4] for r in events if r[5]]
            result.append(f"  {direction} {method}: bước đầu {describe(first)}")
            result.append(f"    đỉnh trong cửa sổ đủ 600 ms: {describe(peaks)}")
    return result


def summarize_replay(pairs):
    raw = [select_source(pair) for pair in pairs]
    tracks = compare(raw)
    events = [
        (i, f"{raw[i - 1].source}->{raw[i].source}") for i in range(1, len(raw))
        if raw[i - 1].source != raw[i].source and step_mm(raw, i) is not None
    ]
    report = []
    event_rows = []
    for method, track in tracks.items():
        valid = sum(sample.position is not None for sample in track)
        lag, count = estimate_lag_ms(raw, track)
        lag_text = f"{lag} ms (n={count})" if lag is not None else f"chưa đủ mẫu (n={count})"
        report.append(f"  {method}: có tọa độ {valid}/{len(raw)}, độ trễ giữ nguồn {lag_text}")
        for i, direction in events:
            first, peak, complete = event_metrics(track, i)
            elapsed = (track[i].stamp_ns - raw[0].stamp_ns) / 1e9
            suffix = "" if complete else " (cửa sổ ngắn hơn 600 ms)"
            report.append(f"    {direction} @ {elapsed:.2f}s: bước đầu {first:.1f} mm, đỉnh {peak:.1f} mm{suffix}")
            event_rows.append((track[i].stamp_ns, direction, method, first, peak, complete))
    return report, event_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    parser.add_argument("--folder", type=Path, default=DEFAULT_FOLDER)
    args = parser.parse_args()
    folder = args.folder.expanduser()
    repo = args.repo.expanduser()
    try:
        pair_config = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base_config = json.loads(
            (repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text()
        )
        for bag in (BAG04, BAG05):
            if not (folder / bag / "metadata.yaml").is_file():
                raise FileNotFoundError(folder / bag / "metadata.yaml")
        _, pairs04 = load_pairs(folder / BAG04, pair_config, base_config)
        _, pairs05 = load_pairs(folder / BAG05, pair_config, base_config)
    except (OSError, ValueError, KeyError, ImportError, RuntimeError) as exc:
        parser.exit(1, f"Không đọc được dữ liệu UR3: {exc}\n")
    if not pairs04 or not pairs05:
        parser.exit(1, "Một trong hai bag không có cặp ghép trong 100 ms.\n")

    controls = controlled_rows(pairs04)
    replay_report, replay_events = summarize_replay(pairs05)
    columns = ("front_stamp_ns", "direction", "method", "first_step_mm",
               "peak_step_mm", "full_600ms")
    write_csv(folder / "09_bag04_chuyen_gia_lap.csv", columns, controls)
    write_csv(folder / "09_bag05_su_kien_chuyen_nguon.csv", columns, replay_events)
    lines = [
        f"ID 16: bag 04 có {len(pairs04)} cặp, bag 05 có {len(pairs05)} cặp",
        "DIRECT = chuyển trực tiếp; EMA150 = EMA liên tục; FADE300 = làm mượt chỉ khi đổi nguồn",
        "Bag 04 — ba phương án bắt đầu từ cùng mẫu ngay trước chuyển giả lập",
        *summarize_controls(controls),
        "Bag 05 — phát lại toàn bộ lượt che khuất",
        *replay_report,
        "Đỉnh là bước dịch chuyển lớn nhất từ lúc đổi nguồn đến 600 ms sau đó.",
        "Độ trễ chỉ đo tương đối với DIRECT trong các đoạn giữ nguồn có chuyển động.",
    ]
    result = "\n".join(lines) + "\n"
    (folder / "09_so_sanh_lam_muot_khi_doi_nguon.txt").write_text(result, encoding="utf-8")
    print(result, end="")


if __name__ == "__main__":
    main()
