cmake_minimum_required(VERSION 3.8)
project(finley_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  src/spawn_finley_joints.py
  src/process_image.py
  src/ik_solver.py
  DESTINATION lib/finley_control
  )

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/SolveIK.action"
)

ament_package()