import csv
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import PoseArray
from rclpy.serialization import deserialize_message
from ur3_pose_tracking_3d.node import JOINT_IDS

folder = Path.home() / "ur3_experiment_data/bao_cao_20261212"
bag = folder / "04_kiem_tra_co_tay_depth_20261212_113353"
pair = json.loads(Path("tools/fusion_ready/pair_measured_20261201.json").read_text())
pair_r, pair_t = np.array(pair["R"]), np.array(pair["t"])
base_r = np.array([
    [-.025576911160, -.746433427928, .664968389690],
    [-.999446233847, .033256435230, -.001111380021],
    [-.021284906983, -.664628578371, -.746870675249],
])
base_t = np.array([-1.400415867432, -.552051010409, 1.985792779038])
idx = list(JOINT_IDS).index(16)
samples = {"front": [], "back": []}
topics = {f"/kinect_{cam}/human_skeleton_depth": cam for cam in samples}
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
            rosbag2_py.ConverterOptions("", ""))
while reader.has_next():
    topic, data, _ = reader.read_next()
    if topic not in topics:
        continue
    cam = topics[topic]
    msg = deserialize_message(data, PoseArray)
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    xyz = None
    if len(msg.poses) > idx:
        pose = msg.poses[idx]
        point = np.array([pose.position.x, pose.position.y, pose.position.z])
        if pose.orientation.w > 0 and np.isfinite(point).all() and point[2] > 0:
            if cam == "back":
                point = pair_r @ point + pair_t
            point[0] *= -1
            xyz = (base_r @ point + base_t) * [-1, -1, 1]
    samples[cam].append((stamp, xyz))

front, back = samples["front"], samples["back"]
candidates = sorted((abs(f[0] - b[0]), i, j)
                    for i, f in enumerate(front) for j, b in enumerate(back)
                    if abs(f[0] - b[0]) <= 100_000_000)

used_front, used_back, matched = set(), set(), []
for _, i, j in candidates:
    if i in used_front or j in used_back:
        continue
    used_front.add(i)
    used_back.add(j)
    timestamp, front_point = front[i]
    matched.append((timestamp, front_point, back[j][1]))
matched.sort(key=lambda row: row[0])

def distance_mm(a, b):
    return 1000 * np.linalg.norm(b - a)

rows = []
for (t0, f0, b0), (t1, f1, b1) in zip(matched, matched[1:]):
    dt_ms = (t1 - t0) / 1e6
    if not 0 < dt_ms <= 300 or any(p is None for p in (f0, b0, f1, b1)):
        continue
    for direction, jump, baseline in (
        ("FRONT->BACK", distance_mm(f0, b1), distance_mm(f0, f1)),
        ("BACK->FRONT", distance_mm(b0, f1), distance_mm(b0, b1)),
    ):
        rows.append((t1, direction, dt_ms, jump, baseline, jump - baseline))

with (folder / "07_chuyen_nguon_nhieu_thoi_diem.csv").open("w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["front_stamp_ns", "direction", "dt_ms", "switch_mm",
                     "keep_source_mm", "difference_mm"])
    writer.writerows(rows)

lines = [f"Cặp đã ghép: {len(matched)}"]
for direction in ("FRONT->BACK", "BACK->FRONT"):
    group = np.array([row[3:] for row in rows if row[1] == direction])
    lines.append(f"{direction}: {len(group)} lần chuyển giả lập")
    if not len(group):
        continue
    jump, baseline, delta = group.T
    lines.extend([
        f"  Chuyển nguồn: trung vị {np.median(jump):.1f} mm | P90 {np.percentile(jump, 90):.1f} mm",
        f"  Giữ nguồn: trung vị {np.median(baseline):.1f} mm | P90 {np.percentile(baseline, 90):.1f} mm",
        f"  Mức tăng theo cặp: trung vị {np.median(delta):+.1f} mm",
        f"  Chuyển nguồn dịch lớn hơn: {int(np.count_nonzero(delta > 0))}/{len(group)}",
    ])
report = "\n".join(lines)
print(report)
(folder / "07_chuyen_nguon_nhieu_thoi_diem.txt").write_text(report + "\n", encoding="utf-8")
