cmake_minimum_required(VERSION 3.8)
project(imu_driver_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ImuRaw.msg"
  "msg/ImuFiltered.msg"
  "msg/ImuEkf.msg"
  "msg/ImuGravity.msg"
  "msg/ImuControl.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

include_directories(include)

set(NODE_DEPS
  rclcpp
  rclcpp_components
  std_msgs
  sensor_msgs
  geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Component library
add_library(imu_node_component SHARED src/imu_node.cpp)
target_compile_definitions(imu_node_component PRIVATE COMPONENT_ONLY)
ament_target_dependencies(imu_node_component ${NODE_DEPS})
target_link_libraries(imu_node_component ${cpp_typesupport_target})
rclcpp_components_register_nodes(imu_node_component "ImuDriverNode")

# Standalone executable
add_executable(imu_node src/imu_node.cpp)
ament_target_dependencies(imu_node ${NODE_DEPS})
target_link_libraries(imu_node ${cpp_typesupport_target})

install(TARGETS imu_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS imu_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

