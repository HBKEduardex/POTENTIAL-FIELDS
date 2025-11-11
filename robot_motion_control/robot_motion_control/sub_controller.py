# robot_motion_control/sub_controller.py
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

class PotentialFieldController(Node):
    def __init__(self):
        super().__init__('potential_field_controller')

        # ===== Parámetros =====
        self.k_attractive     = self.declare_parameter('k_attractive', 1.0).value
        self.k_repulsive      = self.declare_parameter('k_repulsive', 0.3).value
        self.repulsive_range  = self.declare_parameter('repulsive_range', 0.5).value
        self.obstacle_thresh  = self.declare_parameter('obstacle_threshold', 0.15).value

        self.max_speed        = self.declare_parameter('max_speed', 0.5).value
        self.min_speed        = self.declare_parameter('min_speed', 0.05).value
        self.max_angular      = self.declare_parameter('max_angular', 1.5).value

        self.goal_x           = self.declare_parameter('goal_x', 1.0).value
        self.goal_y           = self.declare_parameter('goal_y', 1.0).value
        self.goal_tolerance   = self.declare_parameter('goal_tolerance', 0.3).value

        self.lidar_topic      = self.declare_parameter('lidar_topic', '/lidar_data').value
        self.odom_topic       = self.declare_parameter('odom_topic', '/odom_data').value

        # ===== Estado =====
        self.laser_data = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.goal_reached = False
        self.last_print_time = self.get_clock().now()

        # QoS para datos de sensor
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        # Subscripciones y publicadores
        self.sub_scan = self.create_subscription(LaserScan, self.lidar_topic, self.cb_scan, sensor_qos)
        self.sub_odom = self.create_subscription(Odometry, self.odom_topic, self.cb_odom, 10)
        self.pub_cmd  = self.create_publisher(Twist, '/cmd_vel', 10)

        # Bucle de control
        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info(
            f'✅ Potential Field Controller iniciado — objetivo=({self.goal_x:.2f}, {self.goal_y:.2f})'
        )

    # ===== Callbacks =====
    def cb_scan(self, msg: LaserScan):
        self.laser_data = msg

    def cb_odom(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    # ===== Cálculo de fuerzas =====
    def calculate_attractive_force(self):
        dx = self.goal_x - self.robot_x
        dy = self.goal_y - self.robot_y
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return 0.0, 0.0
        # F_att = k_att * (dx, dy)
        return self.k_attractive * dx, self.k_attractive * dy

    def calculate_repulsive_force(self):
        if self.laser_data is None:
            return 0.0, 0.0
        fx, fy = 0.0, 0.0
        a0 = self.laser_data.angle_min
        da = self.laser_data.angle_increment
        rmin = self.laser_data.range_min
        rmax = self.laser_data.range_max

        for i, r in enumerate(self.laser_data.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < rmin or r > rmax or r > self.repulsive_range:
                continue
            ang = a0 + i * da
            ox, oy = r * math.cos(ang), r * math.sin(ang)
            d = max(1e-3, math.hypot(ox, oy))
            mag = self.k_repulsive * (1.0/d - 1.0/self.repulsive_range) / (d**2)
            if mag <= 0.0:
                continue
            ux, uy = -ox/d, -oy/d
            fx += mag * ux
            fy += mag * uy
        return fx, fy

    # ===== Utilidades =====
    def estimate_min_obstacle(self):
        if self.laser_data is None:
            return None
        vals = [r for r in self.laser_data.ranges if not math.isinf(r) and not math.isnan(r)]
        return min(vals) if vals else None

    @staticmethod
    def normalize_angle(a):
        while a > math.pi: a -= 2.0 * math.pi
        while a < -math.pi: a += 2.0 * math.pi
        return a

    def publish_cmd(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub_cmd.publish(msg)

    # ===== Control principal =====
    def control_loop(self):
        # Calcular distancia al objetivo
        dx = self.goal_x - self.robot_x
        dy = self.goal_y - self.robot_y
        d_goal = math.hypot(dx, dy)

        # Mostrar posición cada 0.5 s
        now = self.get_clock().now()
        if (now - self.last_print_time).nanoseconds * 1e-9 > 0.5:
            self.get_logger().info(
                f"Posición → x={self.robot_x:.2f}, y={self.robot_y:.2f}, dist_goal={d_goal:.2f} m"
            )
            self.last_print_time = now

        # Si llegó al objetivo, detenerse de inmediato
        if d_goal <= self.goal_tolerance:
            if not self.goal_reached:
                self.get_logger().info(f"🎯 Objetivo alcanzado ({d_goal:.2f} m ≤ {self.goal_tolerance:.2f} m). Detenido.")
                self.goal_reached = True
            self.publish_cmd(0.0, 0.0)
            return
        else:
            self.goal_reached = False

        # Calcular fuerzas
        fxa, fya = self.calculate_attractive_force()
        fxr, fyr = self.calculate_repulsive_force()
        fx, fy = fxa + fxr, fya + fyr

        mag = math.hypot(fx, fy)
        if mag < 1e-6:
            self.publish_cmd(0.0, 0.0)
            return

        theta = math.atan2(fy, fx)
        err = self.normalize_angle(theta - self.robot_yaw)

        # ω proporcional (limitado)
        w = max(-self.max_angular, min(self.max_angular, 2.0 * err))
        v = self.max_speed  # sin frenado ni escalado de velocidad

        # Si está girando mucho, reducir un poco la velocidad lineal
        if abs(err) > math.radians(40):
            v = self.min_speed

        self.publish_cmd(v, w)

def main(args=None):
    rclpy.init(args=args)
    node = PotentialFieldController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
