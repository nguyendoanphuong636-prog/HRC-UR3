
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray


class DemoHuman(Node):

    def __init__(self):
        super().__init__('demo_human')

        self.front_pub = self.create_publisher(
            PoseArray,
            '/kinect_front/human_skeleton_base',
            10
        )

        self.back_pub = self.create_publisher(
            PoseArray,
            '/kinect_back/human_skeleton_base',
            10
        )

        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.publish)

        self.get_logger().info(
            'Simulated human started - no Kinect required'
        )

    def publish(self):

        now = self.get_clock().now()

        if now.nanoseconds == 0:
            return

        t = (now - self.start_time).nanoseconds / 1e9

        # Simulated human motion along X
        x = 0.8 + 0.1 * math.sin(t * 0.5)

        # Nose, shoulders, elbows, wrists, hips
        joints = [
            (x, 0.00, 1.65),
            (x, 0.20, 1.45),
            (x, -0.20, 1.45),
            (x, 0.32, 1.20),
            (x, -0.32, 1.20),
            (x - 0.15, 0.34, 1.00),
            (x - 0.15, -0.34, 1.00),
            (x, 0.14, 0.90),
            (x, -0.14, 0.90),
        ]

        for side, publisher in [
            ('front', self.front_pub),
            ('back', self.back_pub)
        ]:

            msg = PoseArray()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = now.to_msg()

            for index, (px, py, pz) in enumerate(joints):

                pose = Pose()
                pose.position.x = px
                pose.position.y = py
                pose.position.z = pz
                pose.orientation.w = 1.0

                # Small simulated camera disagreement
                if side == 'back':
                    pose.position.y += 0.005

                # Simulated occlusion of left wrist
                if side == 'front' and index == 5:
                    pose.position.x = float('nan')
                    pose.position.y = float('nan')
                    pose.position.z = float('nan')
                    pose.orientation.w = 0.0

                msg.poses.append(pose)

            publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DemoHuman()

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

