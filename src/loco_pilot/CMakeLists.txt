cmake_minimum_required(VERSION 3.8)
project(loco_pilot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# GENERATE CUSTOM MESSAGE
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Command.msg"
  DEPENDENCIES std_msgs
)

# INSTALL SCRIPTS
install(PROGRAMS
  loco_brain.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
