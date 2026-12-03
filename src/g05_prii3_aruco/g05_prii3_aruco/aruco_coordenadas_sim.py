#!/usr/bin/env python3
# PBI 4.1 en simulacion: igual que aruco_coordenadas.py pero en vez de abrir la camara USB
# se coge la imagen de la camara cenital del mundo Eurobot (eurobot_gazebo).
#   ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=55
#   ros2 run g05_prii3_aruco aruco_coordenadas_sim
#   ros2 topic echo /overhead_camera/aruco_20
#
# Cada ArUco tiene su topic /overhead_camera/aruco_<ID> con [id, x, y, angulo]:
# x, y = centro del ArUco en la imagen (pixeles), angulo = direccion de su eje x en la imagen
# (de la esquina 0 a la esquina 1, en rad). Si un ArUco deja de verse se publica la lista vacia.
#
# Fase 1 (visual servoing): publica en /g05/imagen_depuracion la imagen con el centro de cada
# ArUco y una flecha hacia donde mira el frente de nuestro robot.
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
import cv2
import numpy as np

ARUCO_ROBOT = 55        # nuestro robot (grupo G05)
FRENTE = math.pi        # en la simulacion el frente es contrario al eje x del ArUco


class ArucoDetectorSimNode(Node):
    def __init__(self):
        super().__init__('aruco_coordenadas_sim')

        self.publishers_aruco = {}   # id -> publisher de /overhead_camera/aruco_<id>
        self.pub_imagen = self.create_publisher(Image, '/g05/imagen_depuracion', 10)

        # Camara cenital de Gazebo
        self.create_subscription(Image, '/overhead_camera/image_raw', self.process_frame, 10)

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, cv2.aruco.DetectorParameters())

    def publicar(self, marker_id, datos):
        if marker_id not in self.publishers_aruco:
            self.publishers_aruco[marker_id] = self.create_publisher(
                Float32MultiArray, f'/overhead_camera/aruco_{marker_id}', 10)
        msg = Float32MultiArray()
        msg.data = datos
        self.publishers_aruco[marker_id].publish(msg)

    def process_frame(self, img_msg):
        # Pasar el mensaje de ROS a imagen de OpenCV (la camara de Gazebo da rgb8)
        frame = np.frombuffer(img_msg.data, dtype=np.uint8).reshape(img_msg.height, img_msg.width, 3)
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        vistos = []
        if ids is not None and len(ids) > 0:
            ids_aplanados = np.ravel(ids)

            for i in range(len(ids_aplanados)):
                esquinas = corners[i][0]
                marker_id = int(ids_aplanados[i])

                centro_x = float(np.mean(esquinas[:, 0]))
                centro_y = float(np.mean(esquinas[:, 1]))
                # Eje x del ArUco: de la esquina 0 (arriba izquierda) a la esquina 1
                eje_x = esquinas[1] - esquinas[0]
                angulo = math.atan2(eje_x[1], eje_x[0])

                self.publicar(marker_id, [float(marker_id), centro_x, centro_y, angulo])
                vistos.append(marker_id)

                # Imagen de depuracion: centro e id de cada ArUco
                centro = (int(centro_x), int(centro_y))
                cv2.circle(frame, centro, 5, (0, 0, 255), -1)
                cv2.putText(frame, str(marker_id), (centro[0] + 8, centro[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                # y una flecha hacia donde mira el frente de nuestro robot
                if marker_id == ARUCO_ROBOT:
                    frente = angulo + FRENTE
                    punta = (int(centro_x + 60 * math.cos(frente)),
                             int(centro_y + 60 * math.sin(frente)))
                    cv2.arrowedLine(frame, centro, punta, (255, 0, 0), 3, tipLength=0.3)

        # Los que se veian antes y ahora no: se publica vacio
        for marker_id in self.publishers_aruco:
            if marker_id not in vistos:
                self.publicar(marker_id, [])

        # Publicar la imagen de depuracion (bgr8)
        img = Image()
        img.header = img_msg.header
        img.height, img.width = frame.shape[0], frame.shape[1]
        img.encoding = 'bgr8'
        img.step = frame.shape[1] * 3
        img.data = frame.tobytes()
        self.pub_imagen.publish(img)

        cv2.imshow("Deteccion ArUco (simulacion)", frame)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = ArucoDetectorSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
