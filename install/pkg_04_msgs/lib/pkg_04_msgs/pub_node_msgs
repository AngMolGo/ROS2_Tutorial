#!/usr/bin/env python3

# # # Módulos (dependencias) # # #
import rclpy # Importa ROS Client Library para Python.
from rclpy.node import Node # Importa la clase Node para la creación de nodos.

from pkg_04_msgs.msg import Promedio

from statistics import mean
from numpy.random import randint

# # # Definición de la clase Publicador # # #
# Se define una clase "SimpleNodePrinter" que hereda de la clase padre Node antes importada.
class PubNodeNumAleat(Node):

    def __init__(self):
        super().__init__('pub_node_num_aleat_means') # Inicialización como se tratara de la clase padre, se crea un nodo con el nombre "simple_node_printer".
        
        self.publisher_ = self.create_publisher(Promedio, 'means', 10)
        
        timer_period = 1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback) # Se creará un timer, cada periodo de tiempo (1s) se llamará a la función callback.

    def timer_callback(self):
        msg = Promedio()
        enteros = randint(0, 100, size=5)
        msg.enteros = list(enteros)
        msg.promedio = enteros.mean()
        msg.msg = f"El promedio de {list(msg.enteros)} es {msg.promedio}"
        self.publisher_.publish(msg)

        self.get_logger().info('Generando random set')
        
def main(args=None):
    rclpy.init(args=args) # Inicializa la comunicación con el sistema de comunicación de ROS2. 

    pub_node_num_aleat = PubNodeNumAleat() # Se crea una instancia de la clase desarrollada.

    rclpy.spin(pub_node_num_aleat) # Mantiene un bucle que permite mantener al nodo minimal_publisher "vivo".

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    pub_node_num_aleat.destroy_node() # Cuando se acaba el bucle se autodestruye el nodo.
    rclpy.shutdown() # Termina la sesión de comunicación con el entorno ROS2.

if __name__ == '__main__':
    main()