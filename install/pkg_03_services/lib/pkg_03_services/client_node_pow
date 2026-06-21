#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from pkg_03_services.srv import PowerInt

from random import randint

class MinimalClientAsync(Node):

    def __init__(self):
        super().__init__('minimal_client_async')
        self.cli = self.create_client(PowerInt, 'power_int')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = PowerInt.Request()

    def send_request(self, base, exponent):
        self.req.base = base
        self.req.exponent = exponent
        return self.cli.call_async(self.req)


def main():
    rclpy.init()

    base = randint(1,100)
    exponent = 2

    minimal_client = MinimalClientAsync()

    future = minimal_client.send_request(base, exponent)

    rclpy.spin_until_future_complete(minimal_client, future)
    
    response = future.result()
    minimal_client.get_logger().info(f'El resultado es: {base}^{exponent}={response.result}')

    minimal_client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()