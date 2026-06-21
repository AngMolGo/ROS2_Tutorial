#!/usr/bin/env python3

# # # Módulos (dependencias) # # #
import rclpy # Importa ROS Client Library para Python.
from rclpy.node import Node # Importa la clase Node para la creación de nodos.

from pkg_04_msgs.msg import Promedio

# # # Definición de la clase Publicador # # #
# Se define una clase "SimpleNodePrinter" que hereda de la clase padre Node antes importada.
class SusNodeNumAleat(Node):

    def __init__(self):
        super().__init__('sus_node_num_aleat_means') # Inicialización como se tratara de la clase padre, se crea un nodo con el nombre "simple_node_printer".
        
        self.subscription = self.create_subscription(Promedio, 'means', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning

    def listener_callback(self, msg):
        mean = msg.promedio
        lista = list(msg.enteros)
        texto = msg.msg
        self.get_logger().info(f'Promedio: {mean} -> Lista: {lista} -> Texto: {texto}')
        

def main(args=None):
    rclpy.init(args=args) # Inicializa la comunicación con el sistema de comunicación de ROS2. 

    sus_node_num_aleat = SusNodeNumAleat() # Se crea una instancia de la clase desarrollada.

    rclpy.spin(sus_node_num_aleat) # Mantiene un bucle que permite mantener al nodo minimal_publisher "vivo".

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    sus_node_num_aleat.destroy_node() # Cuando se acaba el bucle se autodestruye el nodo.
    rclpy.shutdown() # Termina la sesión de comunicación con el entorno ROS2.

if __name__ == '__main__':
    main()