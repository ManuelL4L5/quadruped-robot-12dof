#!/usr/bin/env python3
"""Graba la cámara de Gazebo (/camara/video/image_raw) en un .mp4, con el tiempo simulado de cada cuadro.

Corre con el Python del sistema del WSL Ubuntu-22.04 (OpenCV 4.5 y numpy 1.26), no con ~/venv_control:

    source /opt/ros/humble/setup.bash
    python3 grabar_camara.py /mnt/d/Repos/ra-cuadrupedo/videos/gazebo_X.mp4

Escribe también gazebo_X.csv (cuadro, tiempo simulado en s) para sincronizar con los CSV de la prueba.
Se detiene con Ctrl+C, SIGTERM o creando el archivo <salida>.parar.
"""
import os
import signal
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Grabador(Node):
    def __init__(self, salida):
        super().__init__("grabar_camara", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.salida = salida
        self.video = None
        self.tiempos = open(salida[:-4] + ".csv", "w")
        self.tiempos.write("cuadro,t_sim\n")
        self.n = 0
        self.create_subscription(Image, "/camara/video/image_raw", self.cuadro, qos_profile_sensor_data)

    def cuadro(self, m):
        img = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)
        if m.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        if self.video is None:
            self.video = cv2.VideoWriter(self.salida, cv2.VideoWriter_fourcc(*"mp4v"), 30, (m.width, m.height))
        self.video.write(img)
        self.tiempos.write(f"{self.n},{m.header.stamp.sec + m.header.stamp.nanosec * 1e-9:.4f}\n")
        self.n += 1

    def cerrar(self):
        if self.video is not None:
            self.video.release()
        self.tiempos.close()


def main():
    salida = sys.argv[1]
    rclpy.init()
    g = Grabador(salida)
    seguir = [True]
    signal.signal(signal.SIGTERM, lambda *a: seguir.__setitem__(0, False))
    try:
        while seguir[0] and not os.path.exists(salida + ".parar"):
            rclpy.spin_once(g, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    g.cerrar()
    if os.path.exists(salida + ".parar"):
        os.remove(salida + ".parar")
    print(f"{g.n} cuadros en {salida}", flush=True)
    g.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
