#!/usr/bin/env python3
# Igual que aruco_coordenadas.py pero en simulacion: en vez de abrir la camara USB,
# se coge la imagen de la camara cenital del mundo Eurobot (eurobot_gazebo).
#   ros2 launch eurobot_gazebo eurobot_world.launch.py
#   ros2 run g05_prii3_aruco aruco_coordenadas_sim
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
import cv2
import numpy as np


class ArucoDetectorSimNode(Node):
    def __init__(self):
        super().__init__('aruco_coordenadas_sim')

        self.publisher_ = self.create_publisher(String, '/g05/arucos_coordenadas', 10)

        # Camara cenital de Gazebo
        self.create_subscription(Image, '/overhead_camera/image_raw', self.process_frame, 10)

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, cv2.aruco.DetectorParameters())

    def process_frame(self, img_msg):
        # Pasar el mensaje de ROS a imagen de OpenCV (la camara de Gazebo da rgb8)
        frame = np.frombuffer(img_msg.data, dtype=np.uint8).reshape(img_msg.height, img_msg.width, 3)
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        msg = String()

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            detected_info = []

            ids_aplanados = np.ravel(ids)

            for i in range(len(ids_aplanados)):
                esquinas = corners[i][0]

                centro_x = int(np.mean(esquinas[:, 0]))
                centro_y = int(np.mean(esquinas[:, 1]))
                marker_id = int(ids_aplanados[i])

                info_texto = f"ArUco ID: {marker_id} -> Coordenadas: [X:{centro_x}, Y:{centro_y}]"
                detected_info.append(info_texto)

                cv2.putText(frame, f"ID: {marker_id} ({centro_x},{centro_y})",
                            (centro_x - 40, centro_y - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

            msg.data = " | ".join(detected_info)
        else:
            msg.data = "No ArUcos detectados"

        self.publisher_.publish(msg)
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
