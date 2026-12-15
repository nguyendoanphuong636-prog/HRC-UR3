import ast
import importlib
import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import numpy as np
from ur3_pose_tracking_3d.core import reconstruct

pose_path = Path("src/ur3_pose_tracking_2d/ur3_pose_tracking_2d/pose_node.py")
launch_path = Path("tools/fusion_ready/cameras.launch.py")
for path in (pose_path, launch_path):
    ast.parse(path.read_text(encoding="utf-8"))

class Message:
    def __init__(self, **fields):
        self.__dict__.update(fields)

class Publisher:
    def __init__(self):
        self.messages = []
    def publish(self, message):
        self.messages.append(message)
    def get_subscription_count(self):
        return 1

def fake(name, **attributes):
    module = ModuleType(name)
    module.__dict__.update(attributes)
    return module

circles = []
fake_cv = fake("cv2", COLOR_RGB2BGR=1, COLOR_BGRA2RGB=2, COLOR_RGBA2RGB=3,
               FONT_HERSHEY_SIMPLEX=0, cvtColor=lambda image, mode: image[..., :3].copy(),
               flip=lambda image, axis: image[:, ::-1].copy(),
               circle=lambda image, pixel, *args: circles.append(pixel),
               line=lambda *args: None, putText=lambda *args: None)
modules = {
    "cv2": fake_cv,
    "mediapipe": fake("mediapipe", ImageFormat=SimpleNamespace(SRGB="sRGB"), Image=Message),
    "rclpy": fake("rclpy"),
    "rclpy.node": fake("rclpy.node", Node=object),
    "rclpy.qos": fake("rclpy.qos", qos_profile_sensor_data=object()),
    "sensor_msgs": fake("sensor_msgs"),
    "sensor_msgs.msg": fake("sensor_msgs.msg", Image=Message),
    "std_msgs": fake("std_msgs"),
    "std_msgs.msg": fake("std_msgs.msg", String=Message),
}

image = np.zeros((17, 17, 4), dtype=np.uint8)
image[:, :7, :3] = (35, 70, 130)
image[:, 9:, :3] = (166, 47, 25)
stamp = SimpleNamespace(sec=19, nanosec=220_000_000)
frame = Message(header=SimpleNamespace(stamp=stamp, frame_id="kinect_front_depth_optical_frame"),
                width=17, height=17, step=17*4, encoding="rgba8", data=image.tobytes())
landmarks = [SimpleNamespace(x=0.5, y=0.6, visibility=0.0, presence=0.0) for _ in range(33)]
landmarks[15] = SimpleNamespace(x=0.75, y=0.5, visibility=0.94, presence=0.97)
landmarks[16] = SimpleNamespace(x=0.25, y=0.5, visibility=0.89, presence=0.98)
depth = np.full((17, 17), 2.0)
depth[:, 9:] = 3.0

with patch.dict(sys.modules, modules):
    pose = importlib.import_module("ur3_pose_tracking_2d.pose_node")
    for mirrored in (False, True):
        captured_inputs = []
        circles.clear()
        def detect(image, milliseconds):
            captured_inputs.append(image.data.copy())
            assert milliseconds == 19220
            return SimpleNamespace(pose_landmarks=[landmarks])
        node = pose.Pose2DNode.__new__(pose.Pose2DNode)
        node.input_mirrored = mirrored
        node.max_fps, node.max_width, node.min_visibility = 8, 384, 0.4
        node.frames_seen, node.frames_processed, node.last_mp_ms = 0, 0, -1
        node.last_processed = -1e9
        node.publish_overlay = True
        node.json_pub, node.overlay_pub = Publisher(), Publisher()
        node.get_parameter = lambda _: SimpleNamespace(value="/kinect_front/color_registered/image_raw")
        node.tracker = SimpleNamespace(detect_for_video=detect)
        node.on_image(frame)
        expected_input = image[:, ::-1, :3] if mirrored else image[:, :, :3]
        assert np.array_equal(captured_inputs[0], expected_input)
        payload = json.loads(node.json_pub.messages[0].data)
        assert payload["input_mirrored"] == mirrored and payload["stamp_sec"] == stamp.sec
        assert payload["frame_id"] == frame.header.frame_id and payload["image_width"] == frame.width
        coords = {keypoint["id"]: keypoint["x_norm"] for keypoint in payload["landmarks"]}
        left_x, right_x = (0.25, 0.75) if mirrored else (0.75, 0.25)
        assert (coords[15], coords[16]) == (left_x, right_x)
        assert circles == [(int(left_x * 16), 8), (int(right_x * 16), 8)]
        points = reconstruct(payload["landmarks"], depth, [20,0,8,0,20,8,0,0,1])
        assert (points[15][2], points[16][2]) == ((2.0, 3.0) if mirrored else (3.0, 2.0))
        output = node.overlay_pub.messages[0]
        assert output.header is frame.header and output.data == image[:, :, :3].tobytes()

launch_modules = {
    "launch": fake("launch", LaunchDescription=lambda actions: actions),
    "launch.actions": fake("launch.actions",
                           DeclareLaunchArgument=lambda *args, **kw: ("arg", args, kw),
                           ExecuteProcess=lambda **kw: ("process", kw)),
    "launch.substitutions": fake("launch.substitutions", LaunchConfiguration=lambda key: ("config", key)),
    "launch_ros": fake("launch_ros"),
    "launch_ros.actions": fake("launch_ros.actions", Node=lambda **kw: ("node", kw)),
    "launch_ros.parameter_descriptions": fake("launch_ros.parameter_descriptions", ParameterValue=lambda *a, **kw: (a, kw)),
}
with patch.dict(sys.modules, launch_modules):
    spec = importlib.util.spec_from_file_location("cameras_launch", launch_path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    actions = launch.generate_launch_description()
    assert ("arg", ("input_mirrored",), {"default_value": "true"}) in actions
    poses = [a[1]["cmd"] for a in actions if a[0] == "process" and "ur3_pose_tracking_2d.pose_node" in a[1]["cmd"]]
    assert len(poses) == 2
    assert all(["input_mirrored:=", ("config", "input_mirrored")] in command for command in poses)
print("Verified mirrored and ordinary RGB paths, semantic IDs, restored overlay/depth coordinates, and both launch arguments.")
