#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from pkg_03_services.srv import PowerInt

from math import pow

class MinimalService(Node):

    def __init__(self):
        super().__init__('minimal_service')
        self.srv = self.create_service(PowerInt, 'power_int', self.add_two_ints_callback)
        self.get_logger().info("Servicio en línea")

    def add_two_ints_callback(self, request, response):
        response.result = int(pow(request.base, request.exponent))
        self.get_logger().info(f'Incoming request -> {request.base}^{request.exponent}')
        return response


def main():
    rclpy.init()

    minimal_service = MinimalService()

    rclpy.spin(minimal_service)

    rclpy.shutdown()


if __name__ == '__main__':
    main()