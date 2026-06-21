cmake_minimum_required(VERSION 3.8)
project(pkg_03_services)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclpy REQUIRED)
# Para interfaces .msg y .srv personalizables
find_package(rosidl_default_generators REQUIRED)






# # # # # # # PYTHON EXECUTABLES # # # # # # #

# Los scripts .py se instalan como ejecutables del paquete directamente

install(
  PROGRAMS src/server_node_pow.py # "Agrega el archivo 'src/simple_node_printer.py' como ejecutable del paquete"
  RENAME server_node_pow # Renómbralo con un alias.
  DESTINATION lib/${PROJECT_NAME} # "Los vas a instalar en este directorio de la instalación del paquete."
)

install(
  PROGRAMS src/client_node_pow.py # "Agrega el archivo 'src/simple_node_printer.py' como ejecutable del paquete"
  RENAME client_node_pow # Renómbralo con un alias.
  DESTINATION lib/${PROJECT_NAME} # "Los vas a instalar en este directorio de la instalación del paquete."
)

# # # # # # # # # # # # # # # # # # # # # # # #







# # # # ## # # # # # # # #    SERVICES    # # # # # ## ## # # # # # # # # # #

set(srv_files # Lista de servicios a compilar y se les asigna una "variable"
  "srv/PowerInt.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${srv_files}
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

# # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # #




if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
