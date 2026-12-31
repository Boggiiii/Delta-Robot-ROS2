cmake_minimum_required(VERSION 3.8)
project(delta_robot_serial)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(serial REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Ikin.srv"
  "action/PosTraj.action"
  DEPENDENCIES action_msgs
)
# Needed by every target that uses the interfaces above.
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

include_directories(include)

add_executable(pseudo_arduino src/pseudo_arduino.cpp)
ament_target_dependencies(pseudo_arduino rclcpp serial)

add_executable(delta_joint_pub src/delta_joint_pub.cpp)
ament_target_dependencies(delta_joint_pub rclcpp sensor_msgs serial)

add_executable(ikin_server src/ikin_server.cpp)
ament_target_dependencies(ikin_server rclcpp serial)
target_link_libraries(ikin_server "${cpp_typesupport_target}")

# The planner is a component: a library, plus a generated program that runs it.
# The two cannot have the same name.
add_library(trajectory_plan_component src/trajectory_plan_server.cpp)
ament_target_dependencies(trajectory_plan_component rclcpp rclcpp_action rclcpp_components sensor_msgs)
target_link_libraries(trajectory_plan_component "${cpp_typesupport_target}")
rclcpp_components_register_node(trajectory_plan_component
  PLUGIN "TrajectoryPlanServer"
  EXECUTABLE trajectory_plan_server
)

install(TARGETS pseudo_arduino delta_joint_pub ikin_server
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS trajectory_plan_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Runs the Arduino firmware on the computer, with a stand-in for the Arduino libraries.
  ament_add_gtest(test_firmware test/test_firmware.cpp)
  target_include_directories(test_firmware PRIVATE test/mock_arduino)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  ament_add_gtest(test_serial_connection test/test_serial_connection.cpp)
  ament_target_dependencies(test_serial_connection rclcpp serial)
  ament_add_gtest(test_serial_protocol test/test_serial_protocol.cpp)
  ament_add_gtest(test_trajectory test/test_trajectory.cpp)
endif()

ament_package()
