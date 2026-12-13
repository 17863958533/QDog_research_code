cmake_minimum_required(VERSION 3.0.2)
project(geonav3d_mapping)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/map_edit_manager.py
  scripts/map_package_manager.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
