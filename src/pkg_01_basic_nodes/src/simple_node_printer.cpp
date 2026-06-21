#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses a fancy C++11 lambda
* function to shorten the callback syntax, at the expense of making the
* code somewhat more difficult to understand at first glance. */

class SimpleNodePrinterCpp : public rclcpp::Node
{
public:
  SimpleNodePrinterCpp()
  : Node("simple_node_printer_cpp")
  {
    auto timer_callback =
      [this]() -> void {
        RCLCPP_INFO(this->get_logger(), "¡Hola desde mi nodo en C++!");
      };
    timer_ = this->create_wall_timer(1000ms, timer_callback);
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimpleNodePrinterCpp>());
  rclcpp::shutdown();
  return 0;
}