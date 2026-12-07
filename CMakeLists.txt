cmake_minimum_required(VERSION 3.0.2)
project(frontier_explore)

find_package(catkin REQUIRED)

catkin_package()

## Install the Python node so rosrun / roslaunch can find it after building.
catkin_install_python(PROGRAMS
  scripts/frontier_explore.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install launch files, parameters and the RViz configuration.
install(DIRECTORY launch config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
