cmake_minimum_required(VERSION 3.10)
project(pai_isaac)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install share/ resources used by the launch file (URDF/xacro, controller
# config, runtime config) and resources consumed inside the Isaac Sim
# container (Python runtime module, .kit, scripts).
install(
  DIRECTORY config launch urdf scripts pai_isaac
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
