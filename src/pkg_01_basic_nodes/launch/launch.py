#!/usr/bin/env python3

# Importación de los módulos 
from launch import LaunchDescription
from launch_ros.actions import Node

# Definición de los pasos a seguir durante el launch
def generate_launch_description():
    # Se define una lista de clases Node's, los cuales queremos que se ejecuten
    return LaunchDescription([
        Node(
            package='pkg_01_basic_nodes',
            namespace='basic_nodes',
            executable='simple_node_printer_py',
            name='sim'
        ),
        Node(
            package='pkg_01_basic_nodes',
            namespace='basic_nodes',
            executable='simple_node_printer_cpp',
            name='sim'
        )
    ]) # Se devuelve una clase LaunchDescription con la descripción "compilada" del launch