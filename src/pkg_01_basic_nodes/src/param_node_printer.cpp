#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses a fancy C++11 lambda
* function to shorten the callback syntax, at the expense of making the
* code somewhat more difficult to understand at first glance. */

class ParamNodePrinterCpp : public rclcpp::Node
{
public:
  ParamNodePrinterCpp()
  : Node("param_node_printer_cpp")
  {
    this->declare_parameter("my_parameter", "mundo");

    auto timer_callback =
      [this]() -> void {
        std::string my_param = this->get_parameter("my_parameter").as_string();

        RCLCPP_INFO(this->get_logger(), "¡Hola %s!", my_param.c_str());
      };
    timer_ = this->create_wall_timer(1000ms, timer_callback);
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ParamNodePrinterCpp>());
  rclcpp::shutdown();
  return 0;
}