cmake_minimum_required(VERSION 3.8)
project(finley_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  src/spawn_finley_joints.py
  src/process_image.py
  src/process_image_modified.py
  DESTINATION lib/finley_control
  )

ament_package()