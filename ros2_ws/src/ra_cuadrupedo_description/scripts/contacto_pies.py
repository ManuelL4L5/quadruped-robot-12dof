#!/usr/bin/env python3
"""Convierte los sensores de contacto de Gazebo en un si/no por pie, como los FSR del robot real.

Entrada  /pies/<pata>/contactos  (gazebo_msgs/ContactsState, 100 Hz)
Salida   /pies/<pata>/contacto   (std_msgs/Bool, 50 Hz)      con <pata> = di, dd, ti, td

Un pie toca si el sensor reporto un contacto en los ultimos `retencion` segundos de simulacion
(por defecto 0,05). Se usa la marca de tiempo de los mensajes del sensor, que va a 100 Hz.
"""
import rclpy
from gazebo_msgs.msg import ContactsState
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool

PATAS = ('di', 'dd', 'ti', 'td')


def segundos(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class ContactoPies(Node):
    def __init__(self):
        super().__init__('contacto_pies')
        self.retencion = float(self.declare_parameter('retencion', 0.05).value)
        self.ultimo_contacto = {p: None for p in PATAS}   # tiempo del ultimo mensaje con contacto
        self.ultimo_mensaje = {p: None for p in PATAS}    # tiempo del ultimo mensaje (con o sin contacto)
        self.pubs = {p: self.create_publisher(Bool, f'/pies/{p}/contacto', 10) for p in PATAS}
        for p in PATAS:
            self.create_subscription(ContactsState, f'/pies/{p}/contactos',
                                     lambda msg, p=p: self.recibir(p, msg), qos_profile_sensor_data)
        # temporizador de reloj real: publica a 50 Hz aunque la simulacion vaya mas lenta
        self.create_timer(0.02, self.publicar, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def recibir(self, pata, msg):
        t = segundos(msg.header.stamp)
        self.ultimo_mensaje[pata] = t
        if msg.states:
            self.ultimo_contacto[pata] = t

    def publicar(self):
        for p in PATAS:
            tc, tm = self.ultimo_contacto[p], self.ultimo_mensaje[p]
            toca = tc is not None and tm is not None and tm - tc < self.retencion
            self.pubs[p].publish(Bool(data=toca))


def main():
    rclpy.init()
    nodo = ContactoPies()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:            # al cerrar con Ctrl+C el contexto puede quedar invalido a mitad de spin
        if rclpy.ok():
            raise
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
