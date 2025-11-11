# robot_motion_control/pub_lidar.py
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan

class LidarRelay(Node):
    def __init__(self):
        super().__init__('lidar_relay')
        sensor_qos = QoSProfile(depth=5,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        self.sub = self.create_subscription(LaserScan, '/scan', self.cb, sensor_qos)
        self.pub = self.create_publisher(LaserScan, '/lidar_data', 10)

    def cb(self, msg: LaserScan):
        self.pub.publish(msg)  # reenvía tal cual

def main(args=None):
    rclpy.init(args=args)
    node = LidarRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
