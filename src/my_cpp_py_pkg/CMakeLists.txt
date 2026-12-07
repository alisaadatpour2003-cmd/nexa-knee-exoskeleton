cmake_minimum_required(VERSION 3.5)
project(my_cpp_py_pkg)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(tutorial_interfaces REQUIRED)                         # CHANGE

# Include Cpp "include" directory
include_directories(include)

include_directories(
  ${tutorial_interfaces_INCLUDE_DIRS}
)

# Create Cpp executable
add_executable(motor_executable src/motor_node.cpp)
ament_target_dependencies(motor_executable rclcpp tutorial_interfaces)         # CHANGE
ament_target_dependencies(motor_executable rclcpp)

add_executable(canread_executable src/CANread_node.cpp)
ament_target_dependencies(canread_executable rclcpp tutorial_interfaces)         # CHANGE
ament_target_dependencies(canread_executable rclcpp)

# Install Cpp executables
install(TARGETS
  motor_executable
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  canread_executable
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables

install(PROGRAMS
  scripts/DataGather_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/DataGather_node_w.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/DataGather_node_w_minimal.py
  DESTINATION lib/${PROJECT_NAME}
)


install(PROGRAMS
  scripts/LMR_node.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/sensors_read_simulator.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/LMR_node_flag.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/Control_node_web.py
  DESTINATION lib/${PROJECT_NAME}
)


install(PROGRAMS
  scripts/Control_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/websocket_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
