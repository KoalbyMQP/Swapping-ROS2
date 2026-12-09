cmake_minimum_required(VERSION 3.8)
project(finley_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME})

# TODO: Change to point to a different model of the robot in src/urdf
install(DIRECTORY "models/Humanoid_URDF_9-10/meshes/"
  DESTINATION share/${PROJECT_NAME}/meshes/)

install(DIRECTORY "models/Humanoid_URDF_9-10_camera/meshes/"
  DESTINATION share/${PROJECT_NAME}/meshes/)

install(DIRECTORY "models/Humanoid_URDF_9-10_arm_reduced/meshes/"
  DESTINATION share/${PROJECT_NAME}/meshes/)

ament_package()