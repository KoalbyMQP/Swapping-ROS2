cmake_minimum_required(VERSION 3.8)
project(finley_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch config worlds
  DESTINATION share/${PROJECT_NAME})

# TODO: Change to point to a different model of the robot in src/urdf
# This location needs to change for 
install(DIRECTORY "urdf/Humanoid_URDF_9-10/meshes/"
  DESTINATION share/${PROJECT_NAME}/meshes/)

install(DIRECTORY "urdf/Humanoid_URDF_9-10 camera/meshes/"
  DESTINATION share/${PROJECT_NAME}/meshes/)


ament_package()