
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import Marker, MarkerArray

JOINT_IDS = (0, 11, 12, 13, 14, 15, 16, 23, 24)

CONNECTIONS = (
    (0, 11), (0, 12),
    (11, 12),
    (11, 13), (13, 15),
    (12, 14), (14, 16),
    (11, 23), (12, 24),
    (23, 24)
)


class HumanVisualizer(Node):

    def __init__(self):
        super().__init__('human_skeleton_visualizer')

        self.publisher = self.create_publisher(
            MarkerArray,
            '/human_skeleton_markers',
            10
        )

        self.subscription = self.create_subscription(
            PoseArray,
            '/human_skeleton_base',
            self.callback,
            10
        )

        self.get_logger().info(
            'Human skeleton visualizer ready'
        )

    def make_marker(self, header, marker_id, marker_type):
        marker = Marker()
        marker.header = header
        marker.ns = 'human_skeleton'
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.lifetime.nanosec = 500000000
        return marker

    def callback(self, msg):

        if msg.header.frame_id != 'base_link':
            return

        if len(msg.poses) != len(JOINT_IDS):
            return

        points = {}

        for joint_id, pose in zip(JOINT_IDS, msg.poses):
            p = pose.position

            if all(math.isfinite(v)
                   for v in (p.x, p.y, p.z)):
                points[joint_id] = p

        markers = MarkerArray()

        # Joint spheres
        joints = self.make_marker(
            msg.header, 0, Marker.SPHERE_LIST
        )

        joints.scale.x = 0.045
        joints.scale.y = 0.045
        joints.scale.z = 0.045

        joints.color.r = 0.1
        joints.color.g = 1.0
        joints.color.b = 0.2
        joints.color.a = 1.0

        joints.points = list(points.values())

        if not joints.points:
            joints.action = Marker.DELETE

        markers.markers.append(joints)

        # Skeleton connections
        bones = self.make_marker(
            msg.header, 1, Marker.LINE_LIST
        )

        bones.scale.x = 0.025

        bones.color.r = 0.0
        bones.color.g = 0.8
        bones.color.b = 1.0
        bones.color.a = 1.0

        for a, b in CONNECTIONS:
            if a in points and b in points:
                bones.points.append(points[a])
                bones.points.append(points[b])

        if not bones.points:
            bones.action = Marker.DELETE

        markers.markers.append(bones)

        self.publisher.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = HumanVisualizer()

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

