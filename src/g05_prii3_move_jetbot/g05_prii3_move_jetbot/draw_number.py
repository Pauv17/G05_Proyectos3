import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, Trigger

class DrawNumberJetbotWithServices(Node):
    def __init__(self):
        super().__init__('draw_number_node')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.srv_pause = self.create_service(SetBool, 'pause_resume', self.pause_callback)
        self.srv_restart = self.create_service(Trigger, 'restart_draw', self.restart_callback)

        self.movimientos = [
            ("avanzar", 1.5),
            ("girar_derecha", 1.0),
            ("avanzar", 1.0),
            ("girar_derecha", 1.0),
            ("avanzar", 1.5)
        ]

        self.paso_actual = 0
        self.tiempo_transcurrido = 0.0
        self.is_paused = False

        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.timer_callback)

    def pause_callback(self, request, response):
        self.is_paused = request.data
        if self.is_paused:
            self.stop_robot()
        response.success = True
        return response

    def restart_callback(self, request, response):
        self.paso_actual = 0
        self.tiempo_transcurrido = 0.0
        self.is_paused = False
        response.success = True
        return response

    def timer_callback(self):
        if self.is_paused:
            return 
        
        if self.paso_actual >= len(self.movimientos):
            self.stop_robot()
            return 

        accion, duracion = self.movimientos[self.paso_actual]
        
        msg = Twist()
        if accion == "avanzar":
            msg.linear.x = 0.15
            msg.angular.z = 0.0
        elif accion == "girar_derecha":
            msg.linear.x = 0.0
            msg.angular.z = -1.57
            
        self.publisher_.publish(msg)
        self.tiempo_transcurrido += self.dt

        if self.tiempo_transcurrido >= duracion:
            self.paso_actual += 1
            self.tiempo_transcurrido = 0.0
            self.stop_robot()

    def stop_robot(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = DrawNumberJetbotWithServices()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
