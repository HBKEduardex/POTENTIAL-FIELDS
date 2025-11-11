import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('laser_read')
        self.subscription = self.create_subscription(
            LaserScan,
            'scan',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        timer_period = 0.5
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.front_distance = None
        self.umbral= 2
        self.flag=0
        self.last=0

    def listener_callback(self, msg):
        sensor_values = []
        sensor_values = msg.ranges
        self.front_distance=sensor_values[135]
        self.left_distance  = sensor_values[45]
        self.right_distance = sensor_values[225]
        self.get_logger().info(f"sensor: {self.front_distance}")

    def timer_callback(self):
        #comportamiento del robot
        msg=Twist()
        
        if self.front_distance is not None:
        # Si no hay obstáculo al frente avanza recto
            if (self.front_distance > self.umbral) and self.flag==0:
                msg.linear.x = 1.0
                msg.angular.z = 0.0
                
            else:
                self.get_logger().info(f"izquierda: {self.left_distance}")
                self.get_logger().info(f"derecha: {self.right_distance}")
                if self.last != 0:
                    if self.front_distance > self.umbral:
                        self.flag=0
                        self.last=0
                    else:
                        if self.last==1:
                            msg.linear.x = 0.0
                            msg.angular.z = 2.0
                        else:
                            msg.linear.x = 0.0
                            msg.angular.z = -2.0
                # Si hay obstáculo, decidir a dónde girar
                elif (self.left_distance > self.right_distance) and self.last == 0:
                    # Gira a la izquierda
                    msg.linear.x = 0.0
                    msg.angular.z = 2.0
                    self.last=1
                    self.flag=1
                else:
                    # Gira a la derecha
                    msg.linear.x = 0.0
                    msg.angular.z = -2.0
                    self.last=2
                    self.flag=1
        self.publisher_.publish(msg)

    

def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = MinimalSubscriber()

    rclpy.spin(minimal_subscriber)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()