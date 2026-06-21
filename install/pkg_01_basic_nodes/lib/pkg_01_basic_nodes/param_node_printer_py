#!/usr/bin/env python3

# # # Módulos (dependencias) # # #
import rclpy # Importa ROS Client Library para Python.
from rclpy.node import Node # Importa la clase Node para la creación de nodos.

# # # Definición de la clase Publicador # # #
# Se define una clase "SimpleNodePrinter" que hereda de la clase padre Node antes importada.
class ParamNodePrinterPy(Node):

    def __init__(self):
        super().__init__('param_node_printer_py') # Inicialización como se tratara de la clase padre, se crea un nodo con el nombre "simple_node_printer".
        timer_period = 1  # seconds
        self.declare_parameter('my_parameter', 'mundo')
        self.timer = self.create_timer(timer_period, self.timer_callback) # Se creará un timer, cada periodo de tiempo (1s) se llamará a la función callback.

    def timer_callback(self):
        my_param = self.get_parameter('my_parameter').get_parameter_value().string_value
        self.get_logger().info(f'¡Hola {my_param}!') # El nodo arroja un log con el mensaje "¡Hola desde mi nodo!".

def main(args=None):
    rclpy.init(args=args) # Inicializa la comunicación con el sistema de comunicación de ROS2. 

    param_node_printer_py = ParamNodePrinterPy() # Se crea una instancia de la clase desarrollada.

    rclpy.spin(param_node_printer_py) # Mantiene un bucle que permite mantener al nodo minimal_publisher "vivo".

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    param_node_printer_py.destroy_node() # Cuando se acaba el bucle se autodestruye el nodo.
    rclpy.shutdown() # Termina la sesión de comunicación con el entorno ROS2.

if __name__ == '__main__':
    main()