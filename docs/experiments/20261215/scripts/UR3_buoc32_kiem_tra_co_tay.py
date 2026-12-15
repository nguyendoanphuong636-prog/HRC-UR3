#!/usr/bin/env python3
"""Thử nghiệm ngoại tuyến trên bag đã ghi. Không xuất ROS topic hoặc sửa dữ liệu gốc."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / "docs/experiments/20261214"))
try:
    from UR3_so_sanh_lam_muot import (GAP_LIMIT_NS, Sample, displacement_mm as dist,
                                       load_pairs, select_source)
    from UR3_so_sanh_do_tin_cay_bag20 import confidence_tracks
    from UR3_so_sanh_trung_binh_bag17 import merged_track
    from UR3_thu_kiem_tra_nhay_3d_bag20 import (
        MAX_DISAGREEMENT_MM as D, MAX_JUMP_MM as J, MIN_Y, check_track, metrics, step_summary)
    from UR3_thu_loc_vung_bag20 import gate, read_landmarks
except ImportError as error:
    sys.exit(f"Thiếu module ({error}). Chạy từ thư mục ur3_hri_dev_ws sau khi source ROS và install/setup.bash.")

# Tham số thử nghiệm mới. Chỉ bằng chứng hai camera được làm mới thời hạn này.
MEMORY_NS = 600_000_000


def mapping(a, b):
    """a chứa F15, B15. b chứa F16, B16. BACK là tham chiếu của bag này."""
    if any(x is None for x in (a.front, a.back, b.front, b.back)):
        return None
    same = dist(a.front, a.back), dist(b.front, b.back)
    cross = dist(b.front, a.back), dist(a.front, b.back)
    if max(cross) <= D < min(same):
        return 16
    if max(same) <= D < min(cross):
        return 15
    return None


def hold_identity(left, right):
    """Dữ liệu đã lọc vùng. Không suy từ khung tương lai hoặc nội suy tọa độ."""
    last_id = last_confirm = last_stamp = last_point = None
    pairs, ids, reasons = [], [], []
    for a, b in zip(left, right):
        t = a.stamp_ns
        evidence = mapping(a, b)
        selected = evidence
        reason = "xác nhận hai camera"
        if evidence is not None:
            last_id, last_confirm = evidence, t
        elif a.front is None and b.front is None:
            reason = "FRONT thiếu cả hai cổ tay"
        elif all(p is not None for p in (a.front, b.front, a.back, b.back)):
            reason = "ghép không rõ"
        elif (last_confirm is None or not 0 < t - last_confirm <= MEMORY_NS
              or not 0 < t - last_stamp <= GAP_LIMIT_NS):
            reason = "thiếu xác nhận gần"
        else:
            candidate, other = (a.front, b.front) if last_id == 15 else (b.front, a.front)
            if candidate is None or dist(last_point, candidate) > J:
                reason = "FRONT thiếu hoặc nhảy"
            elif other is not None and dist(last_point, other) <= J:
                reason = "cả hai cổ tay gần mốc cũ"
            elif a.back is not None and dist(candidate, a.back) > D:
                reason = "khác BACK 15"
            elif b.back is not None and dist(candidate, b.back) <= D:
                reason = "gần BACK 16"
            else:
                selected = last_id
                reason = "giữ nhãn ngắn hạn"
        point = {15: a.front, 16: b.front, None: None}[selected]
        if selected is not None:
            last_stamp, last_point = t, point
        pairs.append(a._replace(front=point))
        ids.append(selected)
        reasons.append(reason)
    return pairs, ids, reasons


def replay(pairs, ids, scores15, scores16):
    # Lấy đúng điểm tin cậy ở cùng stamp theo ID gốc được chọn cho FRONT.
    fs = {}
    for p, fid in zip(pairs, ids):
        if fid is None:
            continue
        scores = scores16 if fid == 16 else scores15
        if p.stamp_ns in scores[0]:
            fs[p.stamp_ns] = scores[0][p.stamp_ns]
    raw = [select_source(p) for p in pairs]
    mean = merged_track(pairs, max_merge_dist=float("inf"))
    _, weighted, _ = confidence_tracks(pairs, [fs, scores15[1]], raw, mean)
    return check_track(pairs, weighted)[0]


def guard(track):
    # Mốc là đầu ra đã chấp nhận, kể cả khi có mẫu MISSING xen giữa.
    out, rejected, last = [], {}, None
    for i, sample in enumerate(track):
        if sample.position is not None:
            if last is not None and 0 < sample.stamp_ns - last.stamp_ns <= GAP_LIMIT_NS:
                step = dist(last.position, sample.position)
                if step > J:
                    rejected[i] = step
                    out.append(Sample(sample.stamp_ns, "MISSING", None))
                    continue
            last = sample
        out.append(sample)
    return out, rejected


def analyze(left, right, anchors, scores15, scores16):
    if not left or [(p.stamp_ns, p.back_stamp_ns) for p in left] != [
            (p.stamp_ns, p.back_stamp_ns) for p in right]:
        raise ValueError("Không có cặp hoặc stamp ID 15 và 16 không khớp.")
    if any(p.stamp_ns >= q.stamp_ns for p, q in zip(left, left[1:])):
        raise ValueError("Stamp FRONT trùng hoặc không tăng.")
    # A tái tạo bước 30/31, ghép trước lọc vùng và mặc định FRONT 15 khi thiếu.
    ids0 = [mapping(a, b) or 15 for a, b in zip(left, right)]
    corrected = [a._replace(front=b.front) if fid == 16 else a
                 for a, b, fid in zip(left, right, ids0)]
    baseline, _ = gate(corrected, anchors, MIN_Y, wrist_id=15)
    old = replay(baseline, ids0, scores15, scores16)
    f15, _ = gate(left, anchors, MIN_Y, wrist_id=15)
    f16, _ = gate(right, anchors, MIN_Y, wrist_id=16)
    pairs, ids, reasons = hold_identity(f15, f16)
    identity = replay(pairs, ids, scores15, scores16)
    final, rejected = guard(identity)
    tracks = [old, identity, final]
    steps = [metrics(tr) for tr in tracks]
    origin = left[0].stamp_ns

    def sec(i):
        return (left[i].stamp_ns - origin) / 1e9

    def transition(i):
        return f"{sec(i-1):.3f} → {sec(i):.3f} s"

    def step_text(table, i):
        return f"{table[i]:.1f} mm" if i in table else "không đủ hai mẫu"

    lines = [
        f"Số cặp: {len(left)}. Thời gian tính từ cặp đầu. BACK 15 làm tham chiếu.",
        f"Ngưỡng ghép {D:g} mm, bước {J:g} mm trong {GAP_LIMIT_NS/1e6:g} ms. "
        f"Nhớ nhãn tối đa {MEMORY_NS/1e6:g} ms kể từ xác nhận hai camera.",
        "A = bước 31. B = xác nhận nhãn sau lọc vùng, giữ ngắn hạn khi thiếu điểm, bỏ FRONT nếu mơ hồ.",
        "C = B + kiểm tra bước giữa các đầu ra. MISSING không cập nhật mốc.",
    ]
    for label, tr, table in zip("ABC", tracks, steps):
        valid = [i for i, p in enumerate(tr) if p.position is not None]
        lines.append(f"{label}: {len(valid)}/{len(tr)} có tọa độ | {step_summary(table.values())}")
        if table:
            peak = max(table, key=table.get)
            lines.append(f"  Đỉnh {transition(peak)} | {tr[peak-1].source} → {tr[peak].source}")
        gaps = [(i, j) for i, j in zip(valid, valid[1:]) if j > i+1 or
                tr[j].stamp_ns-tr[i].stamp_ns > GAP_LIMIT_NS]
        if gaps:
            i, j = max(gaps, key=lambda ij: dist(tr[ij[0]].position, tr[ij[1]].position))
            lines.append(f"  {len(gaps)} khoảng gián đoạn, lệch lớn nhất khi có lại tọa độ "
                         f"{dist(tr[i].position,tr[j].position):.1f} mm ({sec(i):.3f} → {sec(j):.3f} s).")
    shared = sorted(set(steps[0]) & set(steps[1]) & set(steps[2]))
    lines.append(f"Đối chiếu trên cùng {len(shared)} bước liền kề:")
    for label, table in zip("ABC", steps):
        lines.append(f"  {label}: {step_summary(table[i] for i in shared)}")
    lost = sum(a.position is not None and c.position is None for a,c in zip(old, final))
    gained = sum(a.position is None and c.position is not None for a,c in zip(old, final))
    lines.append(f"C so với A: mất {lost} mẫu, thêm {gained} mẫu. Riêng kiểm tra đầu ra loại {len(rejected)} mẫu.")
    lines.append("FRONT ở B: " + ", ".join(f"{k} {v}" for k,v in Counter(reasons).most_common()))
    if steps[0]:
        idx = max(steps[0], key=steps[0].get)
        lines.append(f"Tại đỉnh cũ {transition(idx)}: " +
                     " | ".join(f"{k} {step_text(table, idx)}" for k,table in zip("ABC", steps)))
        if idx not in steps[2]:
            lines.append("C thiếu bước tại đỉnh cũ. Không tính đây là bước 0 mm.")
    else:
        idx = 0
    lines.append("Các mẫu quanh đỉnh cũ và đoạn 41 giây (ID là ứng viên FRONT trước kiểm tra 3D):")
    for i, sample in enumerate(final):
        if not (abs(i-idx) <= 3 or 40.60 <= sec(i) <= 41.65):
            continue
        lines.append(f"  {sec(i):.3f} s | F{ids0[i]} → F{ids[i] or '-'} ({reasons[i]}) | "
                     f"A {old[i].source} | B {identity[i].source} | C {sample.source} | "
                     f"bước C {step_text(steps[2],i)}")
    for i, step in rejected.items():
        lines.append(f"  Chặn đầu ra {sec(i):.3f} s, cách mốc gần nhất {step:.1f} mm.")
    lines.append("Chỉ đánh giá độ phủ và độ liên tục. Cần kiểm chứng riêng nhãn giải phẫu và sai số thực.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    bag = parser.parse_args().bag.expanduser().resolve()
    try:
        if not (bag/"metadata.yaml").is_file():
            raise FileNotFoundError(bag/"metadata.yaml")
        pair = json.loads((ROOT/"tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((ROOT/"docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        frames = pair["target_frame"], pair["source_frame"]
        print(f"Đang đọc {bag.name} và ghép hai cổ tay...", flush=True)
        _, left = load_pairs(bag, pair, base, wrist_id=15)
        _, right = load_pairs(bag, pair, base, wrist_id=16)
        anchors, scores15, counts = read_landmarks(bag, frames, wrist_id=15)
        _, scores16, counts16 = read_landmarks(bag, frames, wrist_id=16)
        if not all(counts + counts16):
            raise ValueError("Thiếu landmarks JSON ở một camera.")
        result = f"Bag: {bag.name}\n" + analyze(left, right, anchors, scores15, scores16)
        print(result, end="")
        output = bag.parent / f"32_kiem_tra_co_tay_{bag.name}.txt"
        output.write_text(result, encoding="utf-8")
        print(f"Đã lưu: {output}")
    except (ImportError, OSError, ValueError, RuntimeError, KeyError, TypeError) as error:
        parser.exit(1, f"Dừng phân tích: {error}\n")


if __name__ == "__main__":
    main()
