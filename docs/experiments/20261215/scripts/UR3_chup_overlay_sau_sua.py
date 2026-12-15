#!/usr/bin/env python3
"""Save two live overlays after confirming the mirror correction on both streams."""

import json
from datetime import datetime
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from UR3_chup_RGB_trai_phai import speak


def main():
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    sides = ("front", "back")
    overlays = {}
    correction = {}

    def update_overlay(side, image):
        stamp = image.header.stamp
        overlays[side] = (stamp.sec * 10**9 + stamp.nanosec, image)

    def update_correction(side, message):
        correction[side] = json.loads(message.data).get("input_mirrored")

    def wait_pair(node, from_stamp=0):
        deadline = time.monotonic() + 12.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(correction.get(side) is True and side in overlays for side in sides):
                front, back = (overlays[side][0] for side in sides)
                if min(front, back) >= from_stamp and abs(front - back) <= 100_000_000:
                    return {side: overlays[side][1] for side in sides}
        states = ", ".join(
            f"{side.upper()}: input_mirrored={correction.get(side)}, "
            f"overlay={'có' if side in overlays else 'thiếu'}"
            for side in sides
        )
        raise RuntimeError(f"Chưa nhận được hai overlay trong 100 ms từ hai node đã bật sửa ảnh. {states}")

    synth = shutil.which("espeak-ng") or shutil.which("espeak")
    player = shutil.which("paplay") or shutil.which("pw-play") or shutil.which("aplay")
    if not synth or not player:
        raise RuntimeError("Cần eSpeak và trình phát WAV để nghe hướng dẫn.")

    rclpy.init()
    node = rclpy.create_node("ur3_verify_left_wrist_after_unmirror")
    try:
        for side in sides:
            node.create_subscription(
                Image, f"/kinect_{side}/pose2d/overlay",
                lambda msg, camera=side: update_overlay(camera, msg), qos_profile_sensor_data,
            )
            node.create_subscription(
                String, f"/kinect_{side}/pose2d/landmarks_json",
                lambda msg, camera=side: update_correction(camera, msg), 10,
            )

        print("Đang kiểm tra cả hai node pose và hai luồng overlay...", flush=True)
        wait_pair(node)
        bridge = CvBridge()
        folder = (Path.home() / "ur3_experiment_data"
                  / datetime.now().strftime("kiem_tra_sau_sua_%Y%m%d_%H%M%S"))
        with TemporaryDirectory() as tmp:
            wav = Path(tmp) / "cue.wav"
            speak(synth, player, wav,
                  "Hai camera đã sẵn sàng. Hãy đeo băng đen ở tay trái, giơ tay trái cao hơn tay phải.")
            input("Nhấn Enter khi nghe rõ và sẵn sàng. Bạn có 10 giây để vào vị trí. ")
            time.sleep(10)
            speak(synth, player, wav,
                  "Đang chụp cả hai camera. Giữ tay trái có băng cao hơn tay phải và đứng yên.")
            images = wait_pair(node, node.get_clock().now().nanoseconds)
            folder.mkdir(parents=True)
            for side, image in images.items():
                path = folder / f"{side.upper()}_sau_sua.png"
                pixels = bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
                if not cv2.imwrite(str(path), pixels):
                    raise OSError(f"Không lưu được {path}")
                print(f"Đã lưu: {path}", flush=True)
            speak(synth, player, wav, "Chụp xong cả hai camera. Bạn có thể hạ tay và trở về bàn phím.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ImportError, EOFError, subprocess.SubprocessError) as exc:
        sys.exit(f"Dừng kiểm tra: {exc}")
    except KeyboardInterrupt:
        sys.exit("Đã dừng kiểm tra.")
