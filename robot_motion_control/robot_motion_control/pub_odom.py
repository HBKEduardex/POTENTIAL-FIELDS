# robot_motion_control/pub_odom.py
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class OdomRelay(Node):
    def __init__(self):
        super().__init__('odom_relay')
        self.sub = self.create_subscription(Odometry, '/odom', self.cb, 10)
        self.pub = self.create_publisher(Odometry, '/odom_data', 10)

    def cb(self, msg: Odometry):
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = OdomRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
