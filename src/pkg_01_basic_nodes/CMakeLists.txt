cmake_minimum_required(VERSION 3.8)
project(pkg_01_basic_nodes)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rclpy REQUIRED) # ROS Client Library para Python
find_package(rclcpp REQUIRED) # ROS Client Library para C++






# # # # # # # PYTHON EXECUTABLES # # # # # # #

# Los scripts .py se instalan como ejecutables del paquete directamente

install(
  PROGRAMS src/simple_node_printer.py # "Agrega el archivo 'src/simple_node_printer.py' como ejecutable del paquete"
  RENAME simple_node_printer_py # Renómbralo con un alias.
  DESTINATION lib/${PROJECT_NAME} # "Los vas a instalar en este directorio de la instalación del paquete."
)

install(
  PROGRAMS src/param_node_printer.py # "Agrega el archivo 'src/simple_node_printer.py' como ejecutable del paquete"
  RENAME param_node_printer_py # Renómbralo con un alias.
  DESTINATION lib/${PROJECT_NAME} # "Los vas a instalar en este directorio de la instalación del paquete."
)

# # # # # # # # # # # # # # # # # # # #







# # # # # # # # C++ EXECUTABLES # # # # # # # # # # # #

# Los archivos .cpp tienen que ser compilados, crear sus ejecutables y luego instalarlos como ejecutables del paquete.

add_executable(simple_node_printer_cpp src/simple_node_printer.cpp)  # "Agrega un ejecutable llamado 'wellcome' que ejecuta el código 'src/hola_mundo.cpp'"
ament_target_dependencies(simple_node_printer_cpp rclcpp)
install(
  TARGETS simple_node_printer_cpp  # "Estos son los ejecutables que vas a instalar en la instalación del paquete."
  DESTINATION lib/${PROJECT_NAME}  # "Los vas a instalar en este directorio de la instalación del paquete."
  )

add_executable(param_node_printer_cpp src/param_node_printer.cpp)  # "Agrega un ejecutable llamado 'wellcome' que ejecuta el código 'src/hola_mundo.cpp'"
ament_target_dependencies(param_node_printer_cpp rclcpp)
install(
  TARGETS param_node_printer_cpp  # "Estos son los ejecutables que vas a instalar en la instalación del paquete."
  DESTINATION lib/${PROJECT_NAME}  # "Los vas a instalar en este directorio de la instalación del paquete."
  )

# # # # # # # # # # # # # # # # # # # # # # # # # # # # #






# # # # # # # #     LAUNCHES    # # # # # # # # # # # #

# Instalar archivos de lanzamiento

install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch
)

# # # # # # # # # # # # # # # # # # # # # # # # # # # # #




ament_package()
