cmake_minimum_required(VERSION 3.8)
project(finley_control)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  src/spawn_finley_joints.py
  src/process_image.py
  src/arm_ik_solver.py
  DESTINATION lib/finley_control
  )

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SolveArmIK.srv"
  "msg/JointTargets.msg"
  DEPENDENCIES geometry_msgs
)

ament_package()