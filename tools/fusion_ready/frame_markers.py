"""Display fused nine-joint positions in their real front optical frame."""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import Marker, MarkerArray
from pair_calibration import FRONT

IDS = (0, 11, 12, 13, 14, 15, 16, 23, 24)
EDGES = ((0, 11), (0, 12), (11, 12), (11, 13), (13, 15),
         (12, 14), (14, 16), (11, 23), (12, 24), (23, 24))


class View(Node):
    def __init__(self):
        super().__init__('pair_front_frame_markers')
        self.pub = self.create_publisher(MarkerArray, '/fusion_demo/markers', 10)
        self.create_subscription(PoseArray, '/fusion_demo/fused', self.receive, 10)

    def receive(self, msg):
        if msg.header.frame_id != FRONT or len(msg.poses) != 9:
            return
        points = {joint: pose.position for joint, pose in zip(IDS, msg.poses)
                  if pose.orientation.w > 0 and all(math.isfinite(v) for v in
                     (pose.position.x, pose.position.y, pose.position.z))}
        result = MarkerArray()
        for index, kind in enumerate((Marker.SPHERE_LIST, Marker.LINE_LIST)):
            marker = Marker()
            marker.header = msg.header
            marker.ns, marker.id, marker.type = 'pair_fusion', index, kind
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.035 if index == 0 else 0.015
            marker.scale.y = marker.scale.z = 0.035
            marker.color.g, marker.color.b, marker.color.a = 1.0, 0.3, 1.0
            marker.lifetime.nanosec = 500000000
            marker.points = (list(points.values()) if index == 0 else
                             [points[j] for a, b in EDGES if a in points and b in points for j in (a, b)])
            marker.action = Marker.ADD if marker.points else Marker.DELETE
            result.markers.append(marker)
        self.pub.publish(result)


def main():
    rclpy.init()
    node = View()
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
