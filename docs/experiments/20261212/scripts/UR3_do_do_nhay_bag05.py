import csv
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import PoseArray
from rclpy.serialization import deserialize_message
from ur3_pose_tracking_3d.node import JOINT_IDS

folder = Path.home() / "ur3_experiment_data/bao_cao_20261212"
bag = folder / "05_che_khuat_co_tay_trai_20261212_114655"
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
used_f, used_b, output = set(), set(), []
for _, i, j in candidates:
    if i in used_f or j in used_b:
        continue
    used_f.add(i)
    used_b.add(j)
    stamp, f = front[i]
    _, b = back[j]
    source, xyz = ("FRONT", f) if f is not None else ("BACK", b)
    output.append((stamp, source, xyz))
output.sort(key=lambda row: row[0])

groups = {f"{a}->{b}": [] for a in ("FRONT", "BACK") for b in ("FRONT", "BACK")}
skipped = 0
with (folder / "05_do_nhay_chuyen_nguon.csv").open("w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["front_stamp_ns", "transition", "dt_ms", "distance_mm"])
    for (t0, s0, p0), (t1, s1, p1) in zip(output, output[1:]):
        dt = (t1 - t0) / 1e6
        if p0 is None or p1 is None or not 0 < dt <= 300:
            skipped += 1
            continue
        distance = float(np.linalg.norm(p1 - p0) * 1000)
        transition = f"{s0}->{s1}"
        groups[transition].append(distance)
        writer.writerow([t1, transition, f"{dt:.1f}", f"{distance:.2f}"])

lines = [f"Cap ghep: {len(output)}", f"Buoc bi loai: {skipped}"]
for transition, distances in groups.items():
    line = f"{transition} | n={len(distances)}"
    if distances:
        line += (f" | trung vi {np.median(distances):.1f} mm"
                 f" | P90 {np.percentile(distances, 90):.1f} mm"
                 f" | max {max(distances):.1f} mm")
    lines.append(line)
result = "\n".join(lines)
print(result)
(folder / "05_do_nhay_chuyen_nguon.txt").write_text(result + "\n", encoding="utf-8")
