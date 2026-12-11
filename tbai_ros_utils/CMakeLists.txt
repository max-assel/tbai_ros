cmake_minimum_required(VERSION 3.0.2)
project(tbai_ros_utils)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  src/virtual_joystick.py
  src/global_path_velocity_generator.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
