cmake_minimum_required(VERSION 3.5)
project(pangolin_gmi_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)
install(DIRECTORY meshes/
  DESTINATION share/${PROJECT_NAME}/meshes
)
install(DIRECTORY cfg/
  DESTINATION share/${PROJECT_NAME}/cfg
)

ament_package()
