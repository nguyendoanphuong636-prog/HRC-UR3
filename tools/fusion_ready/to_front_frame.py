"""Transform skeleton positions to front optical frame; preserve source timestamps."""
import copy
import json
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseArray
from pair_calibration import FRONT, BACK


def load_transform(path):
    with open(path) as stream:
        data = json.load(stream)
    if (data.get('schema'), data.get('source_frame'), data.get('target_frame')) != ('kinect_pair_v1', BACK, FRONT):
        raise ValueError('Wrong calibration schema or frames')
    rotation, translation = np.array(data['R'], float), np.array(data['t'], float)
    if rotation.shape != (3, 3) or translation.shape != (3,):
        raise ValueError('Wrong transform dimensions')
    if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        raise ValueError('Nonfinite transform')
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(rotation), 1):
        raise ValueError('Not a proper rigid rotation')
    return rotation, translation


class Transform(Node):
    def __init__(self, path):
        super().__init__('kinect_pair_transform')
        self.rotation, self.translation = load_transform(path)
        self.publishers_by_camera = {}
        for camera in ('front', 'back'):
            self.publishers_by_camera[camera] = self.create_publisher(PoseArray, '/fusion_demo/' + camera, 10)
            self.create_subscription(
                PoseArray, '/kinect_' + camera + '/human_skeleton_depth',
                lambda msg, camera=camera: self.receive(camera, msg), qos_profile_sensor_data)
        self.get_logger().info('Transform active: back -> front optical; positions only, no robot frame')

    def receive(self, camera, msg):
        expected = FRONT if camera == 'front' else BACK
        if msg.header.frame_id != expected or len(msg.poses) != 9:
            self.get_logger().warning('Rejected input: wrong frame or joint count', throttle_duration_sec=5.0)
            return
        out = copy.deepcopy(msg)
        out.header.frame_id = FRONT
        for pose in out.poses:
            p = pose.position
            values = np.array([p.x, p.y, p.z])
            valid = pose.orientation.w > 0 and np.isfinite(values).all()
            if valid and camera == 'back':
                values = self.rotation @ values + self.translation
            if not valid:
                values = [float('nan')] * 3
            p.x, p.y, p.z = map(float, values)
            # Here orientation.w is a validity flag; these are joint positions, not orientations.
            pose.orientation.x = pose.orientation.y = pose.orientation.z = 0.0
            pose.orientation.w = 1.0 if valid else 0.0
        self.publishers_by_camera[camera].publish(out)


def main():
    if len(sys.argv) != 2:
        raise SystemExit('Usage: python3 to_front_frame.py measured_pair.json')
    path = sys.argv[1]
    rclpy.init(args=[])
    node = Transform(path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
