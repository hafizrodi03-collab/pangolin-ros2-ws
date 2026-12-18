cmake_minimum_required(VERSION 3.5)
project(pangolin_gmi_startup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(DIRECTORY cfg/
  DESTINATION share/${PROJECT_NAME}/cfg
)
install(DIRECTORY sh/
  DESTINATION share/${PROJECT_NAME}/sh
)

ament_package()
