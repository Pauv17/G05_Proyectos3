import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

class CollisionAvoidanceTurtlebot(Node):
    def __init__(self):
        super().__init__('collision_avoidance_node')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        # En Gazebo el LiDAR publica con QoS "best effort" (sensor data)
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.safe_distance = 0.3    # Distancia de seguridad en metros
        self.resume_distance = 0.4  # Distancia para volver a avanzar (evita parar/arrancar por el ruido del LiDAR simulado)
        self.obstacle_detected = False

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Nodo de evitación de colisiones (collision.py) iniciado.")

    def scan_callback(self, msg: LaserScan):
        try:
            # Evaluar el rango frontal del LiDAR
            front_ranges = list(msg.ranges[0:15]) + list(msg.ranges[-15:])
            valid_ranges = [r for r in front_ranges if r > msg.range_min and r < msg.range_max]

            limit = self.resume_distance if self.obstacle_detected else self.safe_distance
            if valid_ranges and min(valid_ranges) < limit:
                self.obstacle_detected = True
            else:
                if self.obstacle_detected:
                    self.get_logger().info("Obstáculo desaparecido. Continuando...")
                self.obstacle_detected = False
        except Exception:
            self.obstacle_detected = False

    def control_loop(self):
        msg = Twist()
        if self.obstacle_detected:
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.get_logger().warn("¡Obstáculo enfrente! Frenando...", throttle_duration_sec=1.0)
        else:
            msg.linear.x = 0.12
            msg.angular.z = 0.0

        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CollisionAvoidanceTurtlebot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # Parar el robot al cerrar el nodo
    node.publisher_.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
