cmake_minimum_required(VERSION 3.5)
project(error_manager)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)

add_executable(error_manager_node src/error_manager_node.cpp)
ament_target_dependencies(error_manager_node
  rclcpp
  std_msgs
  rcl_interfaces
)
target_link_libraries(error_manager_node ${Boost_LIBRARIES})

install(TARGETS error_manager_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY cfg/ DESTINATION share/${PROJECT_NAME}/cfg)

ament_package()
