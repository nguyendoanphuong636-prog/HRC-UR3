"""Inspect paired wrist labels and original depth at the three bag-12 returns."""

import argparse
import json
from pathlib import Path

import numpy as np

from UR3_kiem_tra_ba_chu_ky import DEFAULT_BAG, load_pairs
from UR3_so_sanh_ba_lan_front_bat_lai import RETURN_TIMES_S

CAMERAS = ("front", "back")
WRISTS = (15, 16)
NS_PER_SECOND = 1_000_000_000


def timestamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * NS_PER_SECOND + stamp.nanosec


def capture(bag, targets):
    import rosbag2_py
    from geometry_msgs.msg import PoseArray
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image

    messages = {camera: {} for camera in CAMERAS}
    topics = {}
    for camera in CAMERAS:
        prefix = f"/kinect_{camera}"
        topics[f"{prefix}/human_skeleton_depth"] = (camera, "pose", PoseArray)
        topics[f"{prefix}/depth_rect/image_raw"] = (camera, "depth", Image)
        topics[f"{prefix}/depth_rect/camera_info"] = (camera, "info", CameraInfo)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    camera_info = {camera: {} for camera in CAMERAS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in topics:
            continue
        camera, stream, message_type = topics[topic]
        # Intrinsics are constant on each stream. Also keep exact-stamp intrinsics
        # so calibration at an individual sample can be checked when available.
        msg = deserialize_message(data, message_type)
        stamp = timestamp_ns(msg)
        if stream == "info":
            camera_info[camera].setdefault("first", msg)
        if stamp in targets[camera]:
            messages[camera].setdefault(stamp, {})[stream] = msg
    return messages, camera_info


def read_xyz(message, indices):
    points = {}
    if message is None:
        return points
    for joint_id, idx in indices.items():
        if idx >= len(message.poses):
            continue
        pose = message.poses[idx]
        p = pose.position
        xyz = np.array([p.x, p.y, p.z])
        if pose.orientation.w > 0 and np.isfinite(xyz).all() and xyz[2] > 0:
            points[joint_id] = xyz
    return points


def in_base_link(xyz, camera, pair, base):
    if camera == "back":
        xyz = np.asarray(pair["R"]) @ xyz + np.asarray(pair["t"])
    xyz = xyz * [-1, 1, 1]
    return (np.asarray(base["R"]) @ xyz + np.asarray(base["t_m"])) * [-1, -1, 1]


def depth_description(xyz, image, camera_info, exact_info):
    if image is None or camera_info is None:
        return "thiếu ảnh depth trùng stamp hoặc CameraInfo"
    if (image.width != camera_info.width or image.height != camera_info.height
            or image.header.frame_id != camera_info.header.frame_id):
        return "depth và CameraInfo khác kích thước hoặc frame"
    fx, fy, cx, cy = (camera_info.k[i] for i in (0, 4, 2, 5))
    if not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0:
        return "CameraInfo không có nội tham số hợp lệ"
    x, y, z = xyz
    u = int(round(fx*x/z + cx))
    v = int(round(fy*y/z + cy))
    h, w = image.height, image.width
    if not (0 <= u < w and 0 <= v < h):
        return f"pixel ({u},{v}) ngoài ảnh depth"

    encoding = image.encoding.upper()
    if encoding == "32FC1":
        dtype, scale = "f4", 1.0
    elif encoding in ("16UC1", "MONO16"):
        dtype, scale = "u2", 0.001
    else:
        return f"depth có kiểu {image.encoding}, chưa đọc được ROI"
    dtype = np.dtype((">" if image.is_bigendian else "<") + dtype)
    if image.step < w * dtype.itemsize or len(image.data) < h * image.step:
        return "bộ đệm depth hoặc số byte mỗi dòng không hợp lệ"

    depth = np.ndarray((h, w), dtype=dtype, buffer=bytes(image.data),
                       strides=(image.step, dtype.itemsize))
    roi = depth[max(0, v-2):min(h, v+3), max(0, u-2):min(w, u+3)] * scale
    valid = roi[np.isfinite(roi) & (roi > 0.0)]
    center = float(depth[v, u]) * scale
    label = "K cùng stamp" if exact_info else "K từ CameraInfo đầu luồng"
    if not len(valid):
        return f"pixel ({u},{v}), ROI có 0/{roi.size} depth hợp lệ, {label}"
    p10, p90 = np.percentile(valid, [10, 90])
    return (f"pixel ({u},{v}), depth tâm={center:.3f} m, "
            f"ROI {len(valid)}/{roi.size}, median={np.median(valid):.3f} m, "
            f"P10–P90={p10:.3f}–{p90:.3f} m, {label}")


def distance_text(front, back):
    if front is None or back is None:
        return "thiếu mẫu"
    return f"{1000*np.linalg.norm(front-back):.1f} mm"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=DEFAULT_BAG)
    parser.add_argument("--repo", type=Path, default=Path.cwd())
    args = parser.parse_args()
    bag, repo = args.bag.expanduser(), args.repo.expanduser()

    try:
        from ur3_pose_tracking_3d.node import JOINT_IDS

        indices = {jid: list(JOINT_IDS).index(jid) for jid in WRISTS}
        pair = json.loads((repo / "tools/fusion_ready/pair_measured_20261201.json").read_text())
        base = json.loads((repo / "docs/experiments/20261212/data/camera_front_to_ur_base_20261212.json").read_text())
        if not (bag / "metadata.yaml").is_file():
            raise FileNotFoundError(bag / "metadata.yaml")
        print("Đang ghép cặp từ bag ...", flush=True)
        _, pairs = load_pairs(bag, pair, base)
        if not pairs:
            raise ValueError("Không có cặp nào trong 100 ms")
        origin = pairs[0].stamp_ns
        selected = []
        for target in RETURN_TIMES_S:
            i = min(range(len(pairs)),
                    key=lambda j: abs(pairs[j].stamp_ns - origin - target*NS_PER_SECOND))
            elapsed = (pairs[i].stamp_ns - origin) / NS_PER_SECOND
            if abs(elapsed - target) > 0.010:
                raise ValueError(f"Không khớp mốc thử {target:.3f}s với bag đã chọn")
            selected.extend(pairs[i:i+2])

        distances = [
            np.linalg.norm(p.front - p.back) * 1000 for p in pairs
            if p.front is not None and p.back is not None
        ]
        report = [
            f"Bag: {bag.name}",
            f"Cặp cùng có ID 16: {len(distances)}/{len(pairs)}",
        ]
        if distances:
            report.append(
                f"Toàn bag, khoảng cách ID 16: trung vị {np.median(distances):.1f} mm, "
                f"P90 {np.percentile(distances, 90):.1f} mm"
            )
        print("Đang tìm ảnh depth trùng stamp và khớp 15/16 tại các mốc bắt lại ...", flush=True)
        targets = {
            "front": {p.stamp_ns for p in selected},
            "back": {p.back_stamp_ns for p in selected},
        }
        messages, camera_info = capture(bag, targets)
        for p in selected:
            elapsed = (p.stamp_ns - origin) / NS_PER_SECOND
            dt_ms = abs(p.stamp_ns - p.back_stamp_ns) / 1e6
            report.append(f"{elapsed:.3f} s | lệch stamp {dt_ms:.1f} ms")
            transformed = {}
            for camera, stamp in zip(CAMERAS, (p.stamp_ns, p.back_stamp_ns)):
                records = messages[camera].get(stamp, {})
                points = read_xyz(records.get("pose"), indices)
                info = records.get("info", camera_info[camera].get("first"))
                transformed[camera] = {}
                for joint_id in WRISTS:
                    xyz = points.get(joint_id)
                    if xyz is None:
                        report.append(f"  {camera} ID {joint_id}: thiếu điểm hợp lệ")
                        continue
                    transformed[camera][joint_id] = in_base_link(xyz, camera, pair, base)
                    detail = depth_description(xyz, records.get("depth"), info, "info" in records)
                    report.append(
                        f"  {camera} ID {joint_id}: XYZ camera="
                        f"({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m | {detail}"
                    )
            f, b = (transformed[c] for c in CAMERAS)
            report.append(
                "  Khoảng cách trong base_link: "
                + " | ".join(f"{i}→{j} {distance_text(f.get(i), b.get(j))}"
                             for i, j in ((16, 16), (15, 15), (16, 15), (15, 16)))
            )

        result = "\n".join(report) + "\n"
        path = bag.parent / "14_chan_doan_lech_hai_camera.txt"
        path.write_text(result, encoding="utf-8")
        print(result, end="")
        print(f"Đã lưu: {path}")
    except (OSError, ImportError, KeyError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Không hoàn tất bước 14: {exc}\n")


if __name__ == "__main__":
    main()
