"""Compare direct camera switching and time-based EMA on the 12/12 UR3 bags."""

import argparse
import csv
import json
import math
from pathlib import Path
from typing import NamedTuple

import numpy as np

BAG04 = "04_kiem_tra_co_tay_depth_20261212_113353"
BAG05 = "05_che_khuat_co_tay_trai_20261212_114655"
DEFAULT_FOLDER = Path.home() / "ur3_experiment_data/bao_cao_20261212"
TAUS_MS = (0, 80, 150, 250)
PAIR_LIMIT_NS = 100_000_000
GAP_LIMIT_NS = 300_000_000
WRIST_ID = 16


class Pair(NamedTuple):
    stamp_ns: int
    back_stamp_ns: int
    front: np.ndarray | None
    back: np.ndarray | None


class Sample(NamedTuple):
    stamp_ns: int
    source: str
    position: np.ndarray | None


def load_pairs(bag, pair_config, base_config, *, wrist_id=WRIST_ID):
    import rosbag2_py
    from geometry_msgs.msg import PoseArray
    from rclpy.serialization import deserialize_message
    from ur3_pose_tracking_3d.node import JOINT_IDS

    frames = [pair_config["target_frame"], pair_config["source_frame"]]
    if base_config["input_frame"] != frames[0]:
        raise ValueError("Hai tệp hiệu chuẩn không dùng cùng frame Kinect trước.")
    if (base_config["target_frame"] != "base"
            or base_config["input_point_operation_before_rotation"] != "negate_x"
            or base_config["base_to_base_link"] != {
                "translation_m": [0, 0, 0], "quaternion_xyzw": [0, 0, 1, 0]
            }):
        raise ValueError("Quy ước camera → base_link khác phiên ngày 12/12.")

    pair_r = np.asarray(pair_config["R"])
    pair_t = np.asarray(pair_config["t"])
    base_r = np.asarray(base_config["R"])
    base_t = np.asarray(base_config["t_m"])
    wrist = JOINT_IDS.index(wrist_id)
    topics = {
        "/kinect_front/human_skeleton_depth": 0,
        "/kinect_back/human_skeleton_depth": 1,
    }
    samples = [[], []]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in topics:
            continue
        camera = topics[topic]
        msg = deserialize_message(data, PoseArray)
        if msg.header.frame_id != frames[camera]:
            raise ValueError(f"{topic} có frame không khớp: {msg.header.frame_id!r}")
        stamp = msg.header.stamp
        position = None
        if len(msg.poses) > wrist:
            pose = msg.poses[wrist]
            p = pose.position
            raw = np.array([p.x, p.y, p.z])
            if pose.orientation.w > 0 and np.isfinite(raw).all() and raw[2] > 0:
                if camera == 1:
                    raw = pair_r @ raw + pair_t
                raw[0] *= -1
                position = (base_r @ raw + base_t) * [-1, -1, 1]
        samples[camera].append((stamp.sec * 10**9 + stamp.nanosec, position))
    return list(map(len, samples)), match(*samples)


def match(front, back):
    candidates = sorted(
        (abs(f[0] - b[0]), i, j)
        for i, f in enumerate(front)
        for j, b in enumerate(back)
        if abs(f[0] - b[0]) <= PAIR_LIMIT_NS
    )
    used_front, used_back, pairs = set(), set(), []
    for _, i, j in candidates:
        if i in used_front or j in used_back:
            continue
        used_front.add(i)
        used_back.add(j)
        pairs.append(Pair(front[i][0], back[j][0], front[i][1], back[j][1]))
    return sorted(pairs, key=lambda p: p.stamp_ns)


def ema(previous, current, dt_ns, tau_ms):
    if tau_ms == 0:
        return current
    alpha = -math.expm1(-dt_ns / (tau_ms * 1e6))
    return previous + alpha * (current - previous)


def displacement_mm(a, b):
    return 1000 * float(np.linalg.norm(b - a))


def controlled_switches(pairs):
    """Isolate the first EMA update using the prior source point as initial state."""
    rows = []
    for before, after in zip(pairs, pairs[1:]):
        dt = after.stamp_ns - before.stamp_ns
        if not 0 < dt <= GAP_LIMIT_NS or any(
            p is None for p in (before.front, before.back, after.front, after.back)
        ):
            continue
        for direction, old, switched, stayed in (
            ("FRONT->BACK", before.front, after.back, after.front),
            ("BACK->FRONT", before.back, after.front, after.back),
        ):
            for tau in TAUS_MS:
                jump = displacement_mm(old, ema(old, switched, dt, tau))
                same_source = displacement_mm(old, ema(old, stayed, dt, tau))
                rows.append((after.stamp_ns, direction, tau, dt / 1e6, jump, same_source))
    return rows


def select_source(pair):
    if pair.front is not None:
        return Sample(pair.stamp_ns, "FRONT", pair.front)
    if pair.back is not None:
        return Sample(pair.stamp_ns, "BACK", pair.back)
    return Sample(pair.stamp_ns, "MISSING", None)


def replay(raw, tau):
    filtered = []
    for sample in raw:
        position = sample.position
        if filtered and position is not None:
            previous = filtered[-1]
            dt = sample.stamp_ns - previous.stamp_ns
            if previous.position is not None and 0 < dt <= GAP_LIMIT_NS:
                position = ema(previous.position, position, dt, tau)
        filtered.append(Sample(sample.stamp_ns, sample.source, position))
    return filtered


def estimate_lag_ms(raw, filtered):
    """Align measured and filtered trajectories within uninterrupted source runs."""
    grid = np.arange(0, 401, 10)
    # A common sample mask lets every candidate lag use the same observations.
    windows = []
    start = 0
    for end in range(1, len(raw) + 1):
        if end < len(raw):
            previous, current = raw[end - 1], raw[end]
            dt = current.stamp_ns - previous.stamp_ns
            if (previous.position is not None and current.position is not None
                    and previous.source == current.source and 0 < dt <= GAP_LIMIT_NS):
                continue
        segment = raw[start:end]
        filtered_segment = filtered[start:end]
        start = end
        if len(segment) < 3 or segment[0].position is None:
            continue
        times = np.array([(p.stamp_ns - segment[0].stamp_ns) / 1e6 for p in segment])
        points = np.array([p.position for p in segment])

        def interpolate(query):
            return np.column_stack([np.interp(query, times, points[:, k]) for k in range(3)])

        # Require sustained motion (>= 0.10 m/s over the preceding 200 ms).
        motion = np.linalg.norm(points - interpolate(times - 200), axis=1)
        eligible = (times >= 650) & (motion >= 0.020)
        if eligible.any():
            observed = np.array([p.position for p in filtered_segment])[eligible]
            windows.append((times[eligible], times, points, observed))

    count = sum(len(t) for t, _, _, _ in windows)
    if count < 12:
        return None, count

    def error(lag):
        squared_errors = []
        for query, times, points, observed in windows:
            reference = np.column_stack([
                np.interp(query - lag, times, points[:, axis]) for axis in range(3)
            ])
            squared_errors.extend(np.sum((observed - reference) ** 2, axis=1))
        return np.mean(squared_errors)

    return int(min(grid, key=error)), count


def write_csv(path, headings, rows):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(headings)
        writer.writerows(rows)


def describe(values):
    if not values:
        return "n=0"
    return f"n={len(values)}, trung vị {np.median(values):.1f} mm, P90 {np.percentile(values, 90):.1f} mm"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    parser.add_argument("--folder", type=Path, default=DEFAULT_FOLDER)
    args = parser.parse_args()
    repo, folder = args.repo.expanduser(), args.folder.expanduser()
    try:
        pair_config = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base_config = json.loads(
            (repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text()
        )
        for bag in (BAG04, BAG05):
            if not (folder / bag / "metadata.yaml").is_file():
                raise FileNotFoundError(folder / bag / "metadata.yaml")
        counts04, pairs04 = load_pairs(folder / BAG04, pair_config, base_config)
        counts05, pairs05 = load_pairs(folder / BAG05, pair_config, base_config)
    except (OSError, ValueError, KeyError, ImportError, RuntimeError) as exc:
        parser.exit(1, f"Không đọc được dữ liệu UR3: {exc}\n")
    if not pairs04 or not pairs05:
        parser.exit(1, "Một trong hai bag không có cặp ghép trong 100 ms.\n")

    conditions = ("FRONT->BACK", "BACK->FRONT")
    controls = controlled_switches(pairs04)
    raw = [select_source(p) for p in pairs05]
    lines = [
        f"ID {WRIST_ID}, cổ tay trái theo nhãn đã xác nhận ngày 12/12",
        f"Bag 04: FRONT/BACK {counts04[0]}/{counts04[1]}, cặp ghép {len(pairs04)}",
        f"Bag 05: FRONT/BACK {counts05[0]}/{counts05[1]}, cặp ghép {len(pairs05)}",
        "Bag 04 — bước đầu sau giả lập chuyển nguồn, EMA khởi tạo ở mẫu trước chuyển",
    ]
    for tau in TAUS_MS:
        for direction in conditions:
            rows = [r for r in controls if r[1] == direction and r[2] == tau]
            jumps = [r[4] for r in rows]
            extra = [r[4] - r[5] for r in rows]
            detail = f", mức tăng trung vị so với giữ nguồn {np.median(extra):+.1f} mm" if extra else ""
            lines.append(f"  tau={tau:>3} ms {direction}: {describe(jumps)}{detail}")

    write_csv(folder / "08_bag04_chuyen_gia_lap.csv",
              ("front_stamp_ns", "direction", "tau_ms", "dt_ms", "switch_mm", "stay_mm"), controls)

    lines.append("Bag 05 — phát lại liên tục theo quy tắc FRONT ưu tiên, BACK bù")
    replay_rows = []
    for tau in TAUS_MS:
        filtered = replay(raw, tau)
        steps = {direction: [] for direction in conditions}
        for i, (pair, sample, filtered_sample) in enumerate(zip(pairs05, raw, filtered)):
            point = filtered_sample.position
            jump = None
            if i and point is not None and 0 < sample.stamp_ns - raw[i - 1].stamp_ns <= GAP_LIMIT_NS:
                previous = filtered[i - 1]
                if previous.position is not None:
                    jump = displacement_mm(previous.position, point)
                    transition = f"{previous.source}->{sample.source}"
                    if transition in steps:
                        steps[transition].append(jump)
            replay_rows.append((pair.stamp_ns, pair.back_stamp_ns, sample.source, tau,
                                *(point if point is not None else (None,) * 3), jump))

        valid = sum(p.position is not None for p in filtered)
        lag, moving = estimate_lag_ms(raw, filtered)
        lag_text = f"{lag} ms" if lag is not None else "chưa đủ mẫu chuyển động"
        detail = ", ".join(f"{d}={describe(steps[d])}" for d in conditions)
        lines.append(f"  tau={tau:>3} ms: có tọa độ {valid}/{len(raw)}, {detail}")
        lines.append(f"    Độ trễ ước lượng so với tín hiệu trực tiếp: {lag_text} (n={moving})")

    write_csv(folder / "08_bag05_phat_lai.csv",
              ("front_stamp_ns", "back_stamp_ns", "source", "tau_ms",
               "x_m", "y_m", "z_m", "step_mm"), replay_rows)
    lines.append("Độ trễ là độ dịch thời gian khớp tốt nhất trong các đoạn cùng nguồn đang di chuyển.")
    lines.append("Đo độ trễ tương đối với dữ liệu trực tiếp, chưa có vị trí thật theo thời gian.")
    lines.append("Thời gian đạt 90% sau bước đơn vị của EMA lý tưởng: "
                 + ", ".join(f"tau {tau} ms ≈ {tau * math.log(10):.0f} ms" for tau in TAUS_MS if tau))
    result = "\n".join(lines) + "\n"
    (folder / "08_so_sanh_lam_muot.txt").write_text(result, encoding="utf-8")
    print(result, end="")


if __name__ == "__main__":
    main()
