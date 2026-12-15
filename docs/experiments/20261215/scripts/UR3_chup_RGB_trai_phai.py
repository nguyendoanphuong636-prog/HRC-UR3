#!/usr/bin/env python3
"""Capture same-stamp raw and registered Kinect RGB images without geometric edits."""

import argparse
from datetime import datetime
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import time


STREAMS = {
    "rgb_goc": "color/image_raw",
    "rgb_dau_vao_pose": "color_registered/image_raw",
}
CAMERA_NAMES = {"front": "trước", "back": "sau"}


def speak(synth, player, wav, text):
    print(text, flush=True)
    subprocess.run([synth, "-v", "vi", "-s", "140", "-w", str(wav), text],
                   check=True, timeout=15)
    subprocess.run([player, str(wav)], check=True, timeout=20)


def capture_camera(side, output, node, bridge, speak_prompt):
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    frames = {}
    min_stamp_ns = 0
    topics = {stream: f"/kinect_{side}/{suffix}" for stream, suffix in STREAMS.items()}

    def receive(message, stream):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if stamp_ns >= min_stamp_ns:
            frames.setdefault(stamp_ns, {})[stream] = message
            if len(frames) > 6:
                del frames[next(iter(frames))]

    def wait_pair():
        deadline = time.monotonic() + 12.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            for stamp_ns, images in reversed(frames.items()):
                if len(images) == len(STREAMS):
                    return stamp_ns, images
        raise RuntimeError(f"{side.upper()}: chưa nhận được cặp RGB cùng dấu thời gian "
                           f"từ {', '.join(topics.values())}")

    subscriptions = [
        node.create_subscription(Image, topic,
                                 lambda msg, stream=stream: receive(msg, stream),
                                 qos_profile_sensor_data)
        for stream, topic in topics.items()
    ]
    try:
        camera = CAMERA_NAMES[side]
        print(f"Đang kiểm tra luồng RGB của {side.upper()}...", flush=True)
        wait_pair()
        speak_prompt(f"Chuẩn bị chụp camera {camera}. Đứng trước ống kính camera {camera}, "
                     "quay mặt có chữ về phía ống kính.")
        input(f"[{side.upper()}] Nhấn Enter khi nghe rõ và sẵn sàng. Bạn có 10 giây để vào vị trí. ")
        time.sleep(10)
        speak_prompt(f"Đang chụp camera {camera}. Giữ tờ giấy thẳng và giữ yên.")
        frames.clear()
        min_stamp_ns = node.get_clock().now().nanoseconds
        stamp_ns, images = wait_pair()
        for stream, image in images.items():
            path = output / f"{side.upper()}_{stream}.png"
            pixels = bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
            if not cv2.imwrite(str(path), pixels):
                raise OSError(f"Không lưu được {path}")
            print(f"Đã lưu: {path} ({image.width}×{image.height}, "
                  f"stamp {stamp_ns // 10**9}.{stamp_ns % 10**9:09d})")
        speak_prompt(f"Chụp xong camera {camera}. Bạn có thể hạ giấy và về bàn phím.")
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", choices=("front", "back", "both"), default="both",
                        help="Chụp FRONT, BACK hoặc lần lượt cả hai.")
    args = parser.parse_args()
    synth = shutil.which("espeak-ng") or shutil.which("espeak")
    player = shutil.which("paplay") or shutil.which("pw-play") or shutil.which("aplay")
    if not synth or not player:
        parser.exit(1, "Cần eSpeak và một trình phát WAV để nghe lời nhắc.\n")

    try:
        import rclpy
        from cv_bridge import CvBridge

        output = (Path.home() / "ur3_experiment_data"
                  / datetime.now().strftime("kiem_tra_rgb_%Y%m%d_%H%M%S"))
        output.mkdir(parents=True)
        rclpy.init(args=[])
        node = rclpy.create_node("ur3_check_rgb_orientation")
        try:
            bridge = CvBridge()
            sides = ("front", "back") if args.camera == "both" else (args.camera,)
            with TemporaryDirectory() as temp:
                wav = Path(temp) / "cue.wav"
                for side in sides:
                    capture_camera(side, output, node, bridge,
                                   lambda text: speak(synth, player, wav, text))
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        print(f"Ảnh đã lưu trong: {output}")
    except (OSError, RuntimeError, ImportError, EOFError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Dừng kiểm tra RGB: {exc}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\nĐã dừng kiểm tra RGB.\n")


if __name__ == "__main__":
    main()
