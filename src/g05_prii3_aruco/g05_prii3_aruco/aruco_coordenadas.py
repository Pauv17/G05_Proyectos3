#!/usr/bin/env python3
# PBI 4.1: deteccion de ArUcos con la camara cenital (USB).
# Cada ArUco tiene su topic /overhead_camera/aruco_<ID> con [id, x, y, angulo]:
# x, y = centro en la imagen (pixeles), angulo = direccion de su eje x en la imagen (rad).
# Si un ArUco deja de verse se publica la lista vacia.
#   ros2 topic echo /overhead_camera/aruco_20
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray
import cv2
import numpy as np

class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_coordenadas')
        
        self.publisher_ = self.create_publisher(String, '/g05/arucos_coordenadas', 10)
        self.publishers_aruco = {}   # id -> publisher de /overhead_camera/aruco_<id>
        
        # 1. Forzar V4L2 (el driver nativo de vídeo en Linux) para mayor velocidad
        self.cap = cv2.VideoCapture(2, cv2.CAP_V4L2)
        
        # 2. Activar compresión MJPG: Vital para que el USB soporte 1080p a 30 FPS
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        
        # 3. Mantener tu resolución Full HD
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        
        # 4. Eliminar el "lag" vaciando la cola (OpenCV solo leerá el fotograma más reciente)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, cv2.aruco.DetectorParameters())
        
        # 5. Aumentar la velocidad del temporizador de ROS de 10 FPS (0.1) a 30 FPS
        self.timer = self.create_timer(1.0 / 30.0, self.process_frame)

    def publicar(self, marker_id, datos):
        if marker_id not in self.publishers_aruco:
            self.publishers_aruco[marker_id] = self.create_publisher(
                Float32MultiArray, f'/overhead_camera/aruco_{marker_id}', 10)
        msg = Float32MultiArray()
        msg.data = datos
        self.publishers_aruco[marker_id].publish(msg)

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret: return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        
        msg = String()
        vistos = []

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            detected_info = []
            
            # --- Configuración añadida SOLO para dibujar los ejes visuales ---
            height, width, _ = frame.shape
            focal_length = width
            center = (width / 2.0, height / 2.0)
            camera_matrix = np.array(
                [[focal_length, 0, center[0]],
                 [0, focal_length, center[1]],
                 [0, 0, 1]], dtype=float
            )
            dist_coeffs = np.zeros((4, 1), dtype=float)
            marker_length = 0.05 # Tamaño del ArUco (5 cm)
            obj_points = np.array([
                [-marker_length / 2,  marker_length / 2, 0],
                [ marker_length / 2,  marker_length / 2, 0],
                [ marker_length / 2, -marker_length / 2, 0],
                [-marker_length / 2, -marker_length / 2, 0]
            ], dtype=float)
            # -----------------------------------------------------------------
            
            ids_aplanados = np.ravel(ids)
            
            for i in range(len(ids_aplanados)):
                esquinas = corners[i][0]
                
                # Tu código 2D intacto que funciona perfectamente
                centro_x = int(np.mean(esquinas[:, 0]))
                centro_y = int(np.mean(esquinas[:, 1]))
                marker_id = int(ids_aplanados[i])
                
                info_texto = f"ArUco ID: {marker_id} -> Coordenadas: [X:{centro_x}, Y:{centro_y}]"
                detected_info.append(info_texto)

                # PBI 4.1: topic de este ArUco con [id, x, y, angulo]
                cx = float(np.mean(esquinas[:, 0]))
                cy = float(np.mean(esquinas[:, 1]))
                eje_x = esquinas[1] - esquinas[0]   # de la esquina 0 a la esquina 1
                angulo = math.atan2(eje_x[1], eje_x[0])
                self.publicar(marker_id, [float(marker_id), cx, cy, angulo])
                vistos.append(marker_id)
                
                cv2.putText(frame, f"ID: {marker_id} ({centro_x},{centro_y})", 
                            (centro_x - 40, centro_y - 15), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                
                # --- Cálculo de posición e impresión del eje 3D ---
                success, rvec, tvec = cv2.solvePnP(
                    obj_points, esquinas, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                if success:
                    cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs, rvec, tvec, marker_length / 2)
                # --------------------------------------------------
                
            msg.data = " | ".join(detected_info)
        else:
            msg.data = "No ArUcos detectados"

        self.publisher_.publish(msg)

        # Los que se veian antes y ahora no: se publica vacio
        for marker_id in self.publishers_aruco:
            if marker_id not in vistos:
                self.publicar(marker_id, [])

        cv2.imshow("Deteccion ArUco", frame)
        cv2.waitKey(1)

def main():
    rclpy.init()
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()