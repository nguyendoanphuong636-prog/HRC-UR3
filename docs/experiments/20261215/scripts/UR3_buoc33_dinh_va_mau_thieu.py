#!/usr/bin/env python3
"""Thử nghiệm ngoại tuyến trên bag đã ghi. Không xuất ROS topic hoặc sửa dữ liệu gốc."""
import argparse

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


def hold_identity(left, right, memory=MEMORY_NS):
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
        elif (last_confirm is None or not 0 < t - last_confirm <= memory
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
    return check_track(pairs, weighted)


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
    old, _ = replay(baseline, ids0, scores15, scores16)
    f15, status15 = gate(left, anchors, MIN_Y, wrist_id=15)
    f16, _ = gate(right, anchors, MIN_Y, wrist_id=16)
    pairs, ids, reasons = hold_identity(f15, f16)
    identity, details = replay(pairs, ids, scores15, scores16)
    final, rejected = guard(identity)
    tracks = [old, identity, final]
    steps = [metrics(tr) for tr in tracks]
    origin = left[0].stamp_ns

    def sec(i):
        return (left[i].stamp_ns-origin)/1e9

    def valid(tr):
        return {i for i,s in enumerate(tr) if s.position is not None}

    lost = sorted(valid(old) - valid(final))
    gained = sorted(valid(final) - valid(old))
    if not steps[2]:
        raise ValueError("Không có bước liền kề hợp lệ ở C.")
    peak = max(steps[2], key=steps[2].get)
    before = peak-1
    lines = [f"{len(left)} cặp. Thời gian tính từ cặp ghép đầu tiên. BACK 15 làm tham chiếu.",
             f"A {len(valid(old))}, B {len(valid(identity))}, C {len(valid(final))} mẫu có tọa độ.",
             f"C: {step_summary(steps[2].values())}",
             f"Đỉnh C {sec(before):.3f} → {sec(peak):.3f} s | "
             f"{final[before].source} → {final[peak].source} | "
             f"Δt FRONT {(sec(peak)-sec(before))*1e3:.1f} ms, "
             f"Δt BACK {(left[peak].back_stamp_ns-left[before].back_stamp_ns)/1e6:.1f} ms.",
             f"C mất {len(lost)} mẫu và thêm {len(gained)} mẫu so với A. Chặn đầu ra {len(rejected)} mẫu.",
             "Mốc thêm (s): " + (", ".join(f"{sec(i):.3f}" for i in gained) or "không có")]
    # Cùng quy tắc B, chỉ tắt thời gian giữ nhãn. Không dùng dữ liệu tương lai.
    no_pairs, no_ids, _ = hold_identity(f15, f16, memory=0)
    no_mem, _ = replay(no_pairs, no_ids, scores15, scores16)
    diff = valid(identity)-valid(no_mem)
    lines.append(f"Tắt riêng ghi nhớ trong B: {len(valid(no_mem))} mẫu. Bật lại thêm {len(diff)}, "
                 f"mất {len(valid(no_mem)-valid(identity))} mẫu.")
    if steps[0]:
        orig = max(steps[0], key=steps[0].get)
        lines.append(f"Đỉnh A tại {sec(orig):.3f} s, khi tắt ghi nhớ: "
                     f"{no_mem[orig-1].source} → {no_mem[orig].source}.")
    def gap(u,v):
        return "thiếu" if u is None or v is None else f"{dist(u,v):.1f}"
    def point(u):
        return "thiếu" if u is None else "(" + ", ".join(f"{x:.3f}" for x in u) + ")"
    def trace(i):
        states, _, decision = details[i]
        f = "–" if ids[i] is None else str(ids[i])
        why = "chặn đầu ra" if i in rejected else decision
        return (f"{sec(i):.3f} s | A {old[i].source} → C {final[i].source} | F{f} {reasons[i]} | "
                f"B15 {status15[i][1][1]}, {states[1][0]} | {why}")
    lines.append("Các mẫu có ở A nhưng thiếu ở C:")
    for i in lost:
        lines += [trace(i), f"  A {point(old[i].position)} m | F15–F16 {gap(f15[i].front,f16[i].front)} mm"]
    lines.append("Quanh đỉnh C, khoảng cách tính bằng mm trong base_link:")
    window = list(range(max(0,peak-3), min(len(left),peak+3)))
    for i in window:
        p, q = f15[i], f16[i]
        lines.extend([trace(i), f"  B15 {point(p.back)} m | F15–B15 {gap(p.front,p.back)} | "
                      f"F16–B15 {gap(q.front,p.back)} | lệch stamp {abs(p.stamp_ns-p.back_stamp_ns)/1e6:.1f} ms"])
    lines += [f"Qua hai đầu đỉnh C, B15 cũ đến B15 mới {gap(f15[before].back,f15[peak].back)} mm, "
              f"B15 cũ đến B16 mới {gap(f15[before].back,f16[peak].back)} mm, "
              f"B16 cũ đến B15 mới {gap(f16[before].back,f15[peak].back)} mm."]
    selected = sorted(set(lost + window))
    return lines, selected


def inspect_back(bag, left, selected, scores15):
    from UR3_chan_doan_lech_hai_camera import capture, read_xyz, depth_description
    from ur3_pose_tracking_3d.node import JOINT_IDS
    targets = {"front": set(), "back": {left[i].back_stamp_ns for i in selected}}
    data, info = capture(bag, targets)
    indices = {jid:list(JOINT_IDS).index(jid) for jid in (13,15) if jid in JOINT_IDS}
    lines = ["Depth gốc BACK 15 và chiều dài ước tính khuỷu–cổ tay:"]
    for i in selected:
        t = left[i].back_stamp_ns
        rec = data["back"].get(t,{})
        raw = read_xyz(rec.get("pose"), indices)
        s = (left[i].stamp_ns-left[0].stamp_ns)/1e9
        score = scores15[1].get(t)
        q = "thiếu" if score is None else f"{score:.3f}"
        if 15 not in raw:
            lines.append(f"{s:.3f} s | điểm 2D {q} | thiếu BACK 15 3D")
            continue
        depth = depth_description(raw[15], rec.get("depth"), rec.get("info",info["back"].get("first")), "info" in rec)
        arm = f"{dist(raw[13], raw[15]):.1f} mm" if 13 in raw else "thiếu"
        lines.append(f"{s:.3f} s | điểm 2D {q} | B13–B15 {arm} | Z {raw[15][2]:.3f} m | {depth}")
    return lines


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
        print(f"Đang đọc {bag.name} và tái tạo bước 32...", flush=True)
        _, left = load_pairs(bag, pair, base, wrist_id=15)
        _, right = load_pairs(bag, pair, base, wrist_id=16)
        anchors, s15, counts = read_landmarks(bag, frames, wrist_id=15)
        _, s16, _ = read_landmarks(bag, frames, wrist_id=16)
        if not all(counts):
            raise ValueError("Thiếu landmarks JSON ở một camera.")
        lines, selected = analyze(left, right, anchors, s15, s16)
        lines.insert(0, f"Bag: {bag.name}")
        print("Đang đọc depth BACK...",flush=True)
        try:
            lines.extend(inspect_back(bag, left, selected, s15))
        except (ImportError, RuntimeError, ValueError, KeyError, OSError, TypeError) as exc:
            lines.append(f"Không đọc được depth gốc: {exc}")
        lines.append("3D OK trên ảnh chỉ trạng thái ID 15 gốc của từng camera trước lọc và ghép lại.")
        report = bag.parent / f"33_chan_doan_{bag.name}.txt"
        result = "\n".join(lines)+"\n"
        report.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu bảng: {report}", flush=True)
        from UR3_kiem_tra_front_bat_lai import save_overlays
        output = bag.parent / f"33_overlay_{bag.name}.png"
        save_overlays(bag, output, [left[i] for i in selected], left[0].stamp_ns)
        print(f"Đã lưu ảnh: {output}")
    except (ImportError, OSError, ValueError, RuntimeError, KeyError, TypeError) as error:
        parser.exit(1, f"Dừng phân tích: {error}\n")


if __name__ == "__main__":
    main()
