cmake_minimum_required(VERSION 3.8)
project(lab4_commander)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 2. Generate custom interfaces (Services)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ControllerCommand.srv"
  "srv/MissionTarget.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

# 3. Install Python Nodes (ทำให้รัน ros2 run ได้)
# สังเกต path ดีๆ นะ มันต้องชี้ไปที่ไฟล์ในโฟลเดอร์ lab4_commander
install(PROGRAMS
  lab4_commander/arm_manager_node.py
  lab4_commander/manual_control_node.py
  lab4_commander/mission_generator_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# 4. Install Directories (Launch, Rviz, URDF, Meshes)
install(DIRECTORY launch rviz urdf meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()