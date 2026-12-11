cmake_minimum_required(VERSION 3.8)
project(proyecto6gdl)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config launch rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/verificar_cinematica.py scripts/gif_joint_sweep.py scripts/gif_moveit_demo.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
