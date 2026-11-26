#!/usr/bin/env python3
# Detector de ArUcos con la camara del Jetbot.
# Los ArUcos del laboratorio son los de Eurobot 2027: DICT_4X4_100.
#
# Publica:
#   /g05/arucos    (String) -> texto con id y coordenadas, para ver con  ros2 topic echo /g05/arucos
#   /g05/aruco_id  (Int32)  -> id del ArUco detectado (lo usa autonomous_navigation)
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String

# Topic de la camara del Jetbot. Comprobar en clase con:  ros2 topic list | grep image
TOPIC_CAMARA = '/camera/image_raw'


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.pub_texto = self.create_publisher(String, '/g05/arucos', 10)
        self.pub_id = self.create_publisher(Int32, '/g05/aruco_id', 10)
        self.create_subscription(Image, TOPIC_CAMARA, self.imagen_callback, 10)

        diccionario = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        self.detector = cv2.aruco.ArucoDetector(diccionario, cv2.aruco.DetectorParameters())

    def imagen_callback(self, msg):
        # Pasamos la imagen de ROS a OpenCV a mano (cv_bridge falla con NumPy 2)
        frame = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        else:
            frame = frame.copy()

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        texto = String()
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            ids = ids.flatten()
            info = []
            for i in range(len(ids)):
                centro_x = int(np.mean(corners[i][0][:, 0]))
                centro_y = int(np.mean(corners[i][0][:, 1]))
                info.append(f'ArUco ID: {int(ids[i])} -> Coordenadas: [X:{centro_x}, Y:{centro_y}]')
            texto.data = ' | '.join(info)
            self.pub_id.publish(Int32(data=int(ids[0])))
        else:
            texto.data = 'No ArUcos detectados'
        self.pub_texto.publish(texto)

        cv2.imshow('Camara Jetbot - ArUcos', frame)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
